#include "Power_Ctrl.h"
#include "Motion_Task.h"
#include "referee_system.h"

#define CURRENT_TO_TORQUE 1.907e-5f // 电流转矩系数

typedef struct
{
    float alpha;      // 滤波系数 (0-1)，越接近1滤波越强
    float last_value; // 上一次滤波后的值
    bool initialized; // 是否已初始化
} LowPassFilter_t;

// 低通滤波器初始化函数
void LPF_Init(LowPassFilter_t *filter, float alpha)
{
    filter->alpha = alpha;
    filter->last_value = 0.0f;
    filter->initialized = false;
}

// 低通滤波器更新函数
float LPF_Update(LowPassFilter_t *filter, float new_value)
{
    if (!filter->initialized)
    {
        filter->last_value = new_value;
        filter->initialized = true;
        return new_value;
    }

    float filtered_value = filter->alpha * filter->last_value + (1.0f - filter->alpha) * new_value;
    filter->last_value = filtered_value;
    return filtered_value;
}

LowPassFilter_t motor_current_filters[4];

RLS_Info_TypeDef RLS_Power_Info;

void PowerCtrl_Init(PowerCtrl_Typedef *PowerCtrl_Info, Chassis_Tpye_e Type, float Lamda, float P, float PowerCtrl_Param[POWERCTRL_TYPE_NUM])
{
    for (int i = 0; i < 4; i++)
    {
        LPF_Init(&motor_current_filters[i], 0.9f);
    }

    if (Type == MECANUM_CHASSIS)
    {
        RLS_Init(&RLS_Power_Info, 2, 1, Lamda, P);
        PowerCtrl_Info->Param.K1 = PowerCtrl_Param[0];
        PowerCtrl_Info->Param.K2 = PowerCtrl_Param[1];
        PowerCtrl_Info->Param.K3 = PowerCtrl_Param[2];
        PowerCtrl_Info->Param.Err_Lower = PowerCtrl_Param[3];
        PowerCtrl_Info->Param.Err_Upper = PowerCtrl_Param[4];
        RLS_Power_Info.Data.W[0] = PowerCtrl_Info->Param.K1;
        RLS_Power_Info.Data.W[1] = PowerCtrl_Info->Param.K2;
    }
    else if (Type == STEER_CHASSIS)
    {
        RLS_Init(&RLS_Power_Info, 4, 1, Lamda, P);
        PowerCtrl_Info[0].Param.K1 = PowerCtrl_Param[0];
        PowerCtrl_Info[0].Param.K2 = PowerCtrl_Param[1];
        PowerCtrl_Info[0].Param.K3 = PowerCtrl_Param[2];
        PowerCtrl_Info[0].Param.Err_Lower = PowerCtrl_Param[3];
        PowerCtrl_Info[0].Param.Err_Upper = PowerCtrl_Param[4];
        PowerCtrl_Info[1].Param.K1 = PowerCtrl_Param[0];
        PowerCtrl_Info[1].Param.K2 = PowerCtrl_Param[1];
        PowerCtrl_Info[1].Param.K3 = PowerCtrl_Param[2];
        PowerCtrl_Info[1].Param.Err_Lower = PowerCtrl_Param[3];
        PowerCtrl_Info[1].Param.Err_Upper = PowerCtrl_Param[4];
        RLS_Power_Info.Data.W[0] = PowerCtrl_Info[0].Param.K1;
        RLS_Power_Info.Data.W[1] = PowerCtrl_Info[0].Param.K2;
        RLS_Power_Info.Data.W[2] = PowerCtrl_Info[1].Param.K1;
        RLS_Power_Info.Data.W[3] = PowerCtrl_Info[1].Param.K2;
    }
}
void PowerCtrl(PowerCtrl_Typedef *PowerCtrl_Info, Motor_CtrlInfo_Typedef *CtrlInfo[4], DJI_Motor_Info_Typedef *Chassis_Motor[4])
{
    for (int i = 0; i < 4; i++)
    {
        // 对电机电流进行低通滤波
        float filtered_current = LPF_Update(&motor_current_filters[i], Chassis_Motor[i]->Data.current);

        // 使用滤波后的电流计算
        PowerCtrl_Info->Target.Omiga[i] = (Chassis_Motor[i]->Data.velocity);                                    // 转速转角速度
        PowerCtrl_Info->Target.Torque[i] = ((filtered_current + CtrlInfo[i]->Feedforward) * CURRENT_TO_TORQUE); // CtrlInfo[i]->Output * CURRENT_TO_TORQUE;    // 滤波后的电流转换为转矩
        PowerCtrl_Info->Target.Omiga_2[i] = powf(PowerCtrl_Info->Target.Omiga[i], 2.f);
        PowerCtrl_Info->Target.Torque_2[i] = powf(PowerCtrl_Info->Target.Torque[i], 2.f);
        PowerCtrl_Info->Target.Power_In[i] = (PowerCtrl_Info->Param.K1 * PowerCtrl_Info->Target.Torque_2[i] +
                                              PowerCtrl_Info->Param.K2 * PowerCtrl_Info->Target.Omiga_2[i] +
                                              (PowerCtrl_Info->Target.Omiga[i] / 9.55f) * PowerCtrl_Info->Target.Torque[i]);
    }

    PowerCtrl_Info->Sum.Torque2_Sum = PowerCtrl_Info->Target.Torque_2[0] + PowerCtrl_Info->Target.Torque_2[1] + PowerCtrl_Info->Target.Torque_2[2] + PowerCtrl_Info->Target.Torque_2[3];                          // 计算输出总力矩平方和
    PowerCtrl_Info->Sum.Omiga2_Sum = PowerCtrl_Info->Target.Omiga_2[0] + PowerCtrl_Info->Target.Omiga_2[1] + PowerCtrl_Info->Target.Omiga_2[2] + PowerCtrl_Info->Target.Omiga_2[3];                               // 计算输出总角速度平方和
    PowerCtrl_Info->Sum.Power_Sum = PowerCtrl_Info->Target.Power_In[0] + PowerCtrl_Info->Target.Power_In[1] + PowerCtrl_Info->Target.Power_In[2] + PowerCtrl_Info->Target.Power_In[3] + PowerCtrl_Info->Param.K3; // 计算实际功率
    PowerCtrl_Info->Power_Allin = PowerCtrl_Info->Sum.Power_Sum;
    VAL_LIMIT(PowerCtrl_Info->Power_Allin, -PowerCtrl_Info->Power_Max, PowerCtrl_Info->Power_Max);

    RLS_Power_Info.Data.X[0] = PowerCtrl_Info->Sum.Torque2_Sum;
    RLS_Power_Info.Data.X[1] = PowerCtrl_Info->Sum.Omiga2_Sum;
    RLS_Power_Info.Data.U[0] = PowerCtrl_Info->Sum.Power_Sum;
    RLS_Power_Info.Data.Y[0] = super_cap.chassis_power_measure;
    // RLS输入参数更新
    // if (super_cap.is_update == true)
    // {
    //     RLS_Update(&RLS_Power_Info);
    //     super_cap.is_update = false;
    // }

    // PowerCtrl_Info->Param.K1 = RLS_Power_Info.Data.W[0];
    // PowerCtrl_Info->Param.K2 = RLS_Power_Info.Data.W[1];
    // RLS输出参数更新

    for (int i = 0; i < 4; i++)
        PowerCtrl_Info->Err[i] = CtrlInfo[i]->PID1->Err[0];
    // 输入PID误差
    PowerCtrl_Info->Sum.Err_Sum = fabsf(PowerCtrl_Info->Err[0]) + fabsf(PowerCtrl_Info->Err[1]) + fabsf(PowerCtrl_Info->Err[2]) + fabsf(PowerCtrl_Info->Err[3]);
    // 计算PID误差和
    if (PowerCtrl_Info->Sum.Err_Sum > PowerCtrl_Info->Param.Err_Upper)
        PowerCtrl_Info->K = 1;
    else if (PowerCtrl_Info->Sum.Err_Sum < PowerCtrl_Info->Param.Err_Lower)
        PowerCtrl_Info->K = 0;
    else
        PowerCtrl_Info->K = (PowerCtrl_Info->Sum.Err_Sum - PowerCtrl_Info->Param.Err_Lower) / (PowerCtrl_Info->Param.Err_Upper - PowerCtrl_Info->Param.Err_Lower);
    // 计算分配因子K

    for (int i = 0; i < 4; i++)
    {
        PowerCtrl_Info->Menbership[i] = (PowerCtrl_Info->K * (fabs(PowerCtrl_Info->Err[i]) / PowerCtrl_Info->Sum.Err_Sum) + (1 - PowerCtrl_Info->K) * (fabs(PowerCtrl_Info->Target.Power_In[i]) / PowerCtrl_Info->Sum.Power_Sum)); // 港科大P分配
        PowerCtrl_Info->Power_Limit[i] = PowerCtrl_Info->Menbership[i] * PowerCtrl_Info->Power_Allin;
    }

    if (PowerCtrl_Info->Sum.Power_Sum >= PowerCtrl_Info->Power_Max)
    {
        for (int i = 0; i < 4; i++)
        {
            PowerCtrl_Info->A = PowerCtrl_Info->Param.K1;
            PowerCtrl_Info->B = PowerCtrl_Info->Target.Omiga[i] / 9.55f;
            PowerCtrl_Info->C = PowerCtrl_Info->Target.Omiga_2[i] * PowerCtrl_Info->Param.K2 + PowerCtrl_Info->Param.K3 * 0.25f - PowerCtrl_Info->Power_Limit[i];
            PowerCtrl_Info->Delta = powf(PowerCtrl_Info->B, 2.f) - 4 * PowerCtrl_Info->A * PowerCtrl_Info->C;
            // 二次方程系数带入
            if (isnan(PowerCtrl_Info->Delta) == 1 || isinf(PowerCtrl_Info->Delta) == 1 || PowerCtrl_Info->Delta < 0)
                PowerCtrl_Info->Delta = 0;

            if (PowerCtrl_Info->Delta >= 0)
            {
                PowerCtrl_Info->Sqrt = sqrtf(PowerCtrl_Info->Delta);
                if (CtrlInfo[i]->Output >= 0)
                {
                    PowerCtrl_Info->Torque[i] = (-PowerCtrl_Info->B + PowerCtrl_Info->Sqrt) / (2 * PowerCtrl_Info->A);
                    PowerCtrl_Info->Output[i] = (PowerCtrl_Info->Torque[i] / CURRENT_TO_TORQUE); // * k;
                }
                else
                {
                    PowerCtrl_Info->Torque[i] = (-PowerCtrl_Info->B - PowerCtrl_Info->Sqrt) / (2 * PowerCtrl_Info->A);
                    PowerCtrl_Info->Output[i] = (PowerCtrl_Info->Torque[i] / CURRENT_TO_TORQUE); // * k;
                }
            } // 有实数解
            else
            {
                if (CtrlInfo[i]->Output >= 0)
                {
                    PowerCtrl_Info->Torque[i] = (-PowerCtrl_Info->B) / (2 * PowerCtrl_Info->A);
                    PowerCtrl_Info->Output[i] = (PowerCtrl_Info->Torque[i] / CURRENT_TO_TORQUE); // * k;
                }
                else
                {
                    PowerCtrl_Info->Torque[i] = (PowerCtrl_Info->B) / (2 * PowerCtrl_Info->A);
                    PowerCtrl_Info->Output[i] = (PowerCtrl_Info->Torque[i] / CURRENT_TO_TORQUE); // * k;
                }
            } // 无实数解
        }
    }
    else
    {
        for (int i = 0; i < 4; i++)
        {
            PowerCtrl_Info->Output[i] = CtrlInfo[i]->Output;
        }
    }
}

PowerController_Instances_s *initPowerController(PowerController_Config_s *config)
{
    if (config == NULL)
    {
        return NULL;
    }

    PowerController_Instances_s *instance = (PowerController_Instances_s *)malloc(sizeof(PowerController_Instances_s));
    if (instance == NULL)
    {
        return NULL; // 内存分配失败
    }

    memset(instance, 0, sizeof(PowerController_Instances_s)); // 初始化实例

    instance->config = *config;

    return instance;
}

void startPowerController(PowerController_Instances_s *instance)
{
}
