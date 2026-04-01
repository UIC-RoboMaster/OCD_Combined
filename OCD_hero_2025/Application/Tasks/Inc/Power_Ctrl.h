#ifndef POWER_CTRL
#define POWER_CTRL

#include "RLS.h"
#include "motor.h"
#include "math.h"
#include "pid.h"

#define POWERCTRL_TYPE_NUM 5

typedef enum
{
    MECANUM_CHASSIS = 0x01,
    STEER_CHASSIS = 0x02,
} Chassis_Tpye_e;

typedef struct
{
    float *motor_current[4];    // 电机电流
    float *motor_velocity[4];   // 电机转速
    float *motor_pid_err[4];    // 电机PID误差
    float *chassis_power_limit; // 底盘最大功率
    float *chassis_true_power;  // 底盘当前功率
} PowerController_Input_s;

typedef struct
{
    float motor_torque2[4];   // 力矩平方
    float motor_velocity2[4]; // 速度平方
    float motor_power[4];     // 功率
    float motor_pid_err[4];   // 电机PID误差

    float chassis_power;        // 模型预测底盘功率
    float chassis_pid_err;      // 底盘PID误差
    float K_coe;                // 置信度
    float big_p[4];             // 大P
    float motor_limit_power[4]; // 电机功率限制

    float A;
    float B;
    float C;
    float delta;
    float delta_sqrt;
    float motor_limit_torque[4]; // 电机力矩限制
} PowerController_Solve_s;

typedef struct
{
    float motor_current[4]; // 电机电流
} PowerController_Output_s;

typedef struct
{
    float k1;        // 电机转速产生的功率损耗系数
    float k2;        // 电机力矩平方产生的功率损耗系数
    float k3;        // 整个底盘系统的静态损耗
    float err_lower; // PID误差下限
    float err_upper; // PID误差上限

    float RLS_lambda; // RLS算法的lambda值
    float RLS_p;      // RLS算法的P值
} PowerController_Config_s;

typedef struct
{
    PowerController_Input_s input;   // 输入数据
    PowerController_Solve_s solve;   // 中间解算数据
    PowerController_Output_s output; // 输出数据
    PowerController_Config_s config; // 配置参数
} PowerController_Instances_s;

typedef struct
{
    float K1;
    float K2;
    float K3;
    float Err_Lower;
    float Err_Upper;
} PowerCtrl_Parameter_Typedef;

typedef struct
{

    // 经验公式系数

    float A;
    float B;
    float C;
    // 最小二乘法系数
    float Delta;
    float Sqrt;
    // 一元二次方程中间变量

    float K;
    int16_t Power_Max;    // 最大能量
    float Power_Allin;    // 期望输出总功率
    float Power_Limit[4]; // 输出功率限制
    float Menbership[4];  // 隶属度
    float Torque[4];      // 输出力矩

    float Err[4]; // 期望输出电流于电机实际电流

    struct
    {
        float Torque2_Sum;
        float Omiga2_Sum;
        float Power_Sum;
        float Err_Sum;
    } Sum; // 一些数据求和

    struct
    {
        float Power_In[4];
        float Torque[4];
        float Omiga[4];
        float Torque_2[4];
        float Omiga_2[4];
    } Target; // 模型输入的参数

    int16_t Output[4];

    PowerCtrl_Parameter_Typedef Param;

    Chassis_Tpye_e Chassis_Type;

} PowerCtrl_Typedef;

extern void PowerCtrl_Init(PowerCtrl_Typedef *PowerCtrl_Info, Chassis_Tpye_e Type, float Lamda, float P, float PowerCtrl_Param[POWERCTRL_TYPE_NUM]);
extern void PowerCtrl(PowerCtrl_Typedef *PowerCtrl_Info, Motor_CtrlInfo_Typedef *CtrlInfo[4], DJI_Motor_Info_Typedef *Chassis_Motor[4]);

#endif
