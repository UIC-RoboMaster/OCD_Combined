#include "Chassis_Task.h"

#define R 0.1325
#define R_travel 0.55
uint32_t Chassis_SysTick;
Chassis_Info_Typedef Chassis_Info;
#define CHASSIS_TYPE_STEER
#ifdef CHASSIS_TYPE_STEER

PID_Info_TypeDef Pid_Travel[4];
PID_Info_TypeDef Pid_Course_A[4];
PID_Info_TypeDef Pid_Course_V[4];
PID_Info_TypeDef Pid_Vw_A;
PID_Info_TypeDef Pid_Vw_V;
PID_Info_TypeDef Pid_Spin_V;
PID_Info_TypeDef Pid_Tune[4];
PID_Info_TypeDef Pid_PowerBuff;
PID_Info_TypeDef Pid_Supercap;
Power_Ctrl_Typedef PowerCtrl_Info[2];
RLS_Info_TypeDef RLS_Power_Info;
LowPassFilter1p_Info_TypeDef LPF_Current[2][4];

float Vofa_data[5];
static void Chassis_Init(void);
static void Chassis_Taget_Update(void);
static void Chassis_On(void);
static void Chassis_Off(void);
static void Chassis_PidCal(void);
static void State_Judge(void);
static void Power_Ctrl(void);

float Pid_Para[PID_PARAM_NUM][7] =
    {
        [Travel_V] = {21, 0.19, 0, 0, 0, 1000, 16000},
        [Course_A] = {50, 0, 0, 0, 0, 0, 3000},
        [Course_V] = {25, 1, 0, 0, 0, 300, 10000},
        [Vw_A] = {6, 0, 0, 0, 0, 10, 3000},
        [Vw_V] = {21, 0.01, 0, 0, 0, 100, 6600},
        [Spin_V] = {30, 0, 0, 0, 0, 3000, 30000},
};

float Pid_PowerBuff_Param[7] = {3, 0, 1, 0, 0, 0, 21};

void Chassis_Task(void const *argument)
{
    /* USER CODE BEGIN Chassis_Task */
    Chassis_Init();//底盘任务初始化
    /* Infinite loop */
    for (;;)
    {
        Chassis_SysTick++;
        if (Comm_Info.Chassis_Mode != Chassis_OFF)
        {
            Chassis_Taget_Update();//更新目标值
            Chassis_On();//更改校准角度
            Chassis_PidCal();//底盘的PID计算
            if (Chassis_Info.Tune_Flag == true)
                Power_Ctrl();//功率控制
            // Vofa_data[0] = Chassis_Info.Supercap.Chassis_Power;
            // Vofa_data[1] = PowerCtrl_Info[0].Sum.Power_Sum + PowerCtrl_Info[1].Sum.Power_Sum;
            // Vofa_data[2] = Referee_System_Info.power_heat_data.buffer_energy;
            // Vofa_data[3] = Chassis_Info.Supercap.Cap_Percent;
            // Vofa_JustFloat(Vofa_data, 5);
        }
        else
        {
            Chassis_Off();
			Chassis_Info.Supercap.Supercap_Flag=false;
        }
        State_Judge();
        Chassis_Info.Chassis_State = Referee_System_Info.robot_status.mains_power_chassis_output;

        osDelay(1);
    }
    /* USER CODE END Chassis_Task */
}
void Chassis_Init()

{
    Chassis_Info.Tune.Adjust_Angle[FL] = -45;
    Chassis_Info.Tune.Adjust_Angle[FB] = 45;
    Chassis_Info.Tune.Adjust_Angle[RB] = -45;
    Chassis_Info.Tune.Adjust_Angle[RL] = 45;

    Chassis_Info.theta = atan(1.0 / 1.0);
    Chassis_Info.K_Power = 1.f;
    Chassis_Info.remaining_energy = 0;
    Chassis_Info.TextAngle = 45.f;

    PowerCtrl_Info[0].K3 = 3;
    PowerCtrl_Info[0].Err_Lower = 0.01;
    PowerCtrl_Info[0].Err_Upper = 50;
    PowerCtrl_Info[1].K3 = 3.5;
    PowerCtrl_Info[1].Err_Lower = 0.001;
    PowerCtrl_Info[1].Err_Upper = 5000;
    RLS_Init(&RLS_Power_Info, 4, 1, 0.99999, 1e-5);
    RLS_Power_Info.Data.W[0] = 0.192362726;    // 0.186395392;    // 0.175686687;//0.163528457;   // 0.0439663775;
    RLS_Power_Info.Data.W[1] = 1.01644309e-05; // 1.02327049e-05; // 3.57104509e-05;//4.77751246e-5; // 3.05288704e-05;
    RLS_Power_Info.Data.W[2] = 1.91065598;     // 1.7671591;    // 0.266296327;
    RLS_Power_Info.Data.W[3] = 1.81414566e-06; // 1.462551534e-06; // 2.00417981e-6;
    for (int i = 0; i < 4; i++)
    {
        Chassis_Info.Tune.Grab[i] = 0;
        PID_Init(&Pid_Tune[i], PID_VELOCITY, Pid_Para[Course_V], NULL, NULL);
        PID_Init(&Pid_Travel[i], PID_VELOCITY, Pid_Para[Travel_V], NULL, NULL);
        PID_Init(&Pid_Course_A[i], PID_POSITION, Pid_Para[Course_A], NULL, NULL);
        PID_Init(&Pid_Course_V[i], PID_VELOCITY, Pid_Para[Course_V], NULL, NULL);
    }
    for (int j = 0; j < 2; j++)
        for (int i = 0; i < 4; i++)
            LowPassFilter1p_Init(&LPF_Current[j][i], 0.1);
    PID_Init(&Pid_Vw_A, PID_POSITION, Pid_Para[Vw_A], NULL, NULL);
    PID_Init(&Pid_Vw_V, PID_POSITION, Pid_Para[Vw_V], NULL, NULL);
    PID_Init(&Pid_Spin_V, PID_POSITION, Pid_Para[Spin_V], NULL, NULL);
    PID_Init(&Pid_PowerBuff, PID_POSITION, Pid_PowerBuff_Param, NULL, NULL);
    Chassis_Info.Supercap.Supercap_Flag = false;

    Chassis_Info.Forward.Resistance[0] = 0.f;
    Chassis_Info.Forward.Resistance[1] = 0.f;
    Chassis_Info.Forward.Resistance[2] = 0.f;
    Chassis_Info.Forward.Resistance[3] = 0.f;
}
float FindMax(float a, float b)
{
    if (a > b)
        return a;
    else
        return b;
};

void Chassis_Taget_Update()
{
    Chassis_Info.Raw.Vx = f_Ramp_Calc(Chassis_Info.Raw.Vx, Comm_Info.Vx * 10, 15); // Comm_Info.Vx * 10;//f_Ramp_Calc(Chassis_Info.Raw.Vx, Comm_Info.Vx * 10, 15);
    Chassis_Info.Raw.Vy = f_Ramp_Calc(Chassis_Info.Raw.Vy, Comm_Info.Vy * 10, 15);
    // Comm_Info.Vy * 10;//f_Ramp_Calc(Chassis_Info.Raw.Vy, Comm_Info.Vy * 10, 15);
    Chassis_Info.MidAngle = (Motor_Gimbal[GIMBAL_MOTOR_YAW].Data.Angle + 90.f + Chassis_Info.TextAngle);
    if (Chassis_Info.MidAngle > 180)
        Chassis_Info.MidAngle -= 360;
    if (Chassis_Info.MidAngle < -180)
        Chassis_Info.MidAngle += 360;

    Chassis_Info.Transform.COS = arm_cos_f32((Chassis_Info.MidAngle * DegreesToRadians));
    Chassis_Info.Transform.SIN = arm_sin_f32((Chassis_Info.MidAngle * DegreesToRadians));
    Chassis_Info.Target.Vx = (Chassis_Info.Raw.Vy * Chassis_Info.Transform.SIN + Chassis_Info.Raw.Vx * Chassis_Info.Transform.COS);
    Chassis_Info.Target.Vy = (Chassis_Info.Raw.Vy * Chassis_Info.Transform.COS - Chassis_Info.Raw.Vx * Chassis_Info.Transform.SIN);

    switch (Comm_Info.Chassis_Mode)
    {

    case Chassis_Follow:
        if (Chassis_Info.MidAngle > 90)
            Chassis_Info.MidAngle -= 180;
        if (Chassis_Info.MidAngle < -90)
            Chassis_Info.MidAngle += 180;
        Chassis_Info.Target.Gimbal_Angle = f_Ramp_Calc(Chassis_Info.Target.Gimbal_Angle, Chassis_Info.MidAngle, 15);
        PID_Calculate(&Pid_Vw_A, 0, Chassis_Info.Target.Gimbal_Angle);
        PID_Calculate(&Pid_Vw_V, Pid_Vw_A.Output, Motor_Gimbal[GIMBAL_MOTOR_YAW].Data.Velocity);
        if (fabs(Pid_Vw_V.Output) >= 10.f)
            Chassis_Info.Target.Vw = Pid_Vw_V.Output;
        else
            Chassis_Info.Target.Vw = Pid_Vw_V.Output * 0.01;
        break;
    case Chassis_Spin:

//        if (Comm_Info.LastChassis_Mode != Comm_Info.Chassis_Mode)
//            Chassis_Info.Mode_Grab++;
//        int k = -1;
//        k = powf(k, Chassis_Info.Mode_Grab);
//反小陀螺

        Chassis_Info.Target.Vw =  -PID_Calculate(&Pid_Spin_V, (750.f + 20 * Referee_System_Info.robot_status.robot_level), INS_Info.Yaw_Gyro);
        break;

    default:
        Chassis_Info.Target.Vw = 0;
        Chassis_Info.Target.Vx = 0;
        Chassis_Info.Target.Vy = 0;
        Chassis_Info.Raw.Vw = 0;
        Chassis_Info.Raw.Vx = 0;
        Chassis_Info.Raw.Vy = 0;
        break;
    }

    Chassis_Info.Target.Angle[FL] = atan2f((Chassis_Info.Target.Vy + Chassis_Info.Target.Vw * arm_cos_f32(Chassis_Info.theta) * R),
                                           (Chassis_Info.Target.Vx + Chassis_Info.Target.Vw * arm_sin_f32(Chassis_Info.theta) * R)) *
                                    RadiansToDegrees;

    Chassis_Info.Target.Angle[FB] = atan2f((Chassis_Info.Target.Vy - Chassis_Info.Target.Vw * arm_cos_f32(Chassis_Info.theta) * R),
                                           (Chassis_Info.Target.Vx + Chassis_Info.Target.Vw * arm_sin_f32(Chassis_Info.theta) * R)) *
                                    RadiansToDegrees;

    Chassis_Info.Target.Angle[RB] = atan2f((Chassis_Info.Target.Vy - Chassis_Info.Target.Vw * arm_cos_f32(Chassis_Info.theta) * R),
                                           (Chassis_Info.Target.Vx - Chassis_Info.Target.Vw * arm_sin_f32(Chassis_Info.theta) * R)) *
                                    RadiansToDegrees;

    Chassis_Info.Target.Angle[RL] = atan2f((Chassis_Info.Target.Vy + Chassis_Info.Target.Vw * arm_cos_f32(Chassis_Info.theta) * R),
                                           (Chassis_Info.Target.Vx - Chassis_Info.Target.Vw * arm_sin_f32(Chassis_Info.theta) * R)) *
                                    RadiansToDegrees;
//舵向解算

    for (int i = 0; i < 4; i++)
    {
        Chassis_Info.Abs.Input[i] = -Chassis_Info.Target.Angle[i];
        if (Chassis_Info.Target.Vx || Chassis_Info.Target.Vy)
            Chassis_Info.Abs.Measure[i] = Motor_Course[i].Data.Angle - Chassis_Info.Tune.zero[0][i] + Chassis_Info.TextAngle;
        else
            Chassis_Info.Abs.Measure[i] = Motor_Course[i].Data.Angle - Chassis_Info.Tune.zero[0][i];
    }
    for (int i = 0; i < 4; i++)
    {
        if (Chassis_Info.Abs.Input[i] > 180.f)
            Chassis_Info.Abs.Input[i] -= 360.f;
        else if (Chassis_Info.Abs.Input[i] < -180.f)
            Chassis_Info.Abs.Input[i] += 360.f;
    }
    for (int i = 0; i < 4; i++)
    {
        if (Chassis_Info.Abs.Measure[i] > 180.f)
            Chassis_Info.Abs.Measure[i] -= 360.f;
        else if (Chassis_Info.Abs.Measure[i] < -180.f)
            Chassis_Info.Abs.Measure[i] += 360.f;
        Chassis_Info.Target.Error[i] = Chassis_Info.Abs.Input[i] - Chassis_Info.Abs.Measure[i];
    }
    for (int i = 0; i < 4; i++)
    {
        Chassis_Info.Abs.Error[i] = Chassis_Info.Abs.Input[i] - Chassis_Info.Abs.Measure[i];

        if (Chassis_Info.Abs.Error[i] > 180.f)
            Chassis_Info.Abs.Error[i] -= 360;
        else if (Chassis_Info.Abs.Error[i] < -180.f)
            Chassis_Info.Abs.Error[i] += 360;
    }
    //将舵向角限制在-180°到180°之间，实现一个丝滑的过渡。

    Chassis_Info.Target.Wheelrpm[FL] = -sqrtf(powf(Chassis_Info.Target.Vx + Chassis_Info.Target.Vw * arm_sin_f32(Chassis_Info.theta), 2.f) + powf(Chassis_Info.Target.Vy + Chassis_Info.Target.Vw * arm_cos_f32(Chassis_Info.theta) * R_travel, 2.f));
    Chassis_Info.Target.Wheelrpm[FB] = -sqrtf(powf(Chassis_Info.Target.Vx - Chassis_Info.Target.Vw * arm_sin_f32(Chassis_Info.theta), 2.f) + powf(Chassis_Info.Target.Vy - Chassis_Info.Target.Vw * arm_cos_f32(Chassis_Info.theta) * R_travel, 2.f));
    Chassis_Info.Target.Wheelrpm[RB] = -sqrtf(powf(Chassis_Info.Target.Vx + Chassis_Info.Target.Vw * arm_sin_f32(Chassis_Info.theta), 2.f) + powf(Chassis_Info.Target.Vy - Chassis_Info.Target.Vw * arm_cos_f32(Chassis_Info.theta) * R_travel, 2.f));
    Chassis_Info.Target.Wheelrpm[RL] = -sqrtf(powf(Chassis_Info.Target.Vx - Chassis_Info.Target.Vw * arm_sin_f32(Chassis_Info.theta), 2.f) + powf(Chassis_Info.Target.Vy + Chassis_Info.Target.Vw * arm_cos_f32(Chassis_Info.theta) * R_travel, 2.f));
    //轮向解算
}

void Chassis_On()
{

    if (fabs(INS_Info.Roll_Gyro) > 50 || fabs(INS_Info.Pitch_Gyro) > 50)
    {
        for (int i = 0; i < 4; i++)
            Chassis_Info.Tune.Adjust_Angle[i] = 0;
    }
    else
    {
        for (int i = 0; i < 4; i++)
        {
            float a = -1;
            a = powf(a, i + 1);
            Chassis_Info.Tune.Adjust_Angle[i] = a * 45.f;
        }
    }

    if ((Chassis_Info.Tune.Grab[0] <= 3) && (Chassis_Info.Tune.Grab[1] <= 3) && (Chassis_Info.Tune.Grab[2] <= 3) && (Chassis_Info.Tune.Grab[3] <= 3))
        Chassis_Info.Tune_Flag = false;
    else
        Chassis_Info.Tune_Flag = true;
}

void Chassis_Off()
{
    Chassis_Info.Tune_Flag = false;
    for (int i = 0; i < 4; i++)
    {
        Chassis_Info.Tune.Grab[i] = 0;
        Chassis_Info.Output.Angle[i] = 0;
        Chassis_Info.Output.Wheelrpm[i] = 0;
        Chassis_Info.Tune.Angle[i] = 0;
    }
} //

void Chassis_PidCal()
{
    for (int i = 0; i < 4; i++)
    {
        if (Chassis_Info.Tune.Last_State[i] == 0 && Chassis_Info.Tune.State[i] == 1)
            Chassis_Info.Tune.Record1[i] = Motor_Course[i].Data.Angle;
    }
    for (int i = 0; i < 4; i++)
    {
        if (Chassis_Info.Tune.Last_State[i] == 1 && Chassis_Info.Tune.State[i] == 0)
        {
            Chassis_Info.Tune.Record2[i] = Motor_Course[i].Data.Angle;
            Chassis_Info.Tune.zero[0][i] = (Chassis_Info.Tune.Record1[i] + Chassis_Info.Tune.Record2[i]) / 2.f;
        }
    }

    if (((Chassis_Info.Target.Vx || Chassis_Info.Target.Vy) || Chassis_Info.Target.Vw) && Chassis_Info.Tune_Flag)
    {

        if (Comm_Info.Chassis_Mode == Chassis_Follow)
        {
            for (int i = 0; i < 4; i++)
            {

                if (fabsf(Chassis_Info.Abs.Error[i]) < 90.f)
                {

                    PID_Calculate(&Pid_Course_A[i], Chassis_Info.Abs.Error[i], 0);
                    Chassis_Info.Output.Angle[i] = PID_Calculate(&Pid_Course_V[i], Pid_Course_A[i].Output, Motor_Course[i].Data.Velocity);
                    Chassis_Info.Output.Wheelrpm[i] = PID_Calculate(&Pid_Travel[i], Chassis_Info.Target.Wheelrpm[i], Motor_Travel[i].Data.Velocity);
                }
                else if (fabsf(Chassis_Info.Abs.Error[i]) >= 90.f)
                {
                    if (Chassis_Info.Target.Angle[i] >= 0)
                    {
                        PID_Calculate(&Pid_Course_A[i], Chassis_Info.Target.Error[i] + 180, 0);
                        Chassis_Info.Output.Angle[i] = PID_Calculate(&Pid_Course_V[i], Pid_Course_A[i].Output, Motor_Course[i].Data.Velocity);
                        Chassis_Info.Output.Wheelrpm[i] = PID_Calculate(&Pid_Travel[i], -Chassis_Info.Target.Wheelrpm[i], Motor_Travel[i].Data.Velocity);
                    }
                    if (Chassis_Info.Target.Angle[i] < 0)
                    {
                        PID_Calculate(&Pid_Course_A[i], Chassis_Info.Target.Error[i] - 180, 0);
                        Chassis_Info.Output.Angle[i] = PID_Calculate(&Pid_Course_V[i], Pid_Course_A[i].Output, Motor_Course[i].Data.Velocity);
                        Chassis_Info.Output.Wheelrpm[i] = PID_Calculate(&Pid_Travel[i], -Chassis_Info.Target.Wheelrpm[i], Motor_Travel[i].Data.Velocity);
                    }
                }
            }
        }
        else if (Comm_Info.Chassis_Mode == Chassis_Spin) 
        {
            for (int i = 0; i < 4; i++)
            {
                PID_Calculate(&Pid_Course_A[i], Chassis_Info.Abs.Error[i], 0);
                Chassis_Info.Output.Angle[i] = PID_Calculate(&Pid_Course_V[i], Pid_Course_A[i].Output, Motor_Course[i].Data.Velocity);
                Chassis_Info.Output.Wheelrpm[i] = PID_Calculate(&Pid_Travel[i], Chassis_Info.Target.Wheelrpm[i], Motor_Travel[i].Data.Velocity);
            }
        }
    }
    //非校准模式下，进行跟随或小陀螺任务
    else if (((Chassis_Info.Target.Vx == 0 && Chassis_Info.Target.Vy == 0) && Chassis_Info.Target.Vw == 0) || (Chassis_Info.Tune_Flag == false) || Comm_Info.Chassis_Mode == Chassis_Tune)
    {

        for (int i = 0; i < 4; i++)
            if (Chassis_Info.Tune.Last_State[i] == 0 && Chassis_Info.Tune.State[i] == 1 || Chassis_Info.Tune.Last_State[i] == 1 && Chassis_Info.Tune.State[i] == 0)
                Chassis_Info.Tune.Grab[i]++;

        for (int i = 0; i < 4; i++)
        {
            Chassis_Info.Output.Wheelrpm[i] = PID_Calculate(&Pid_Travel[i], 0, Motor_Travel[i].Data.Velocity);
            float a = -1;
            a = powf(a, i);
            if (Chassis_Info.Tune.State[i] == 0)
            {
                if (Chassis_Info.Tune.Grab[i] < 1)
                {
                    Chassis_Info.Tune.Angle[i] += 0.03f;
                    PID_Calculate(&Pid_Course_A[i], Chassis_Info.Tune.Angle[i], 0);
                    PID_Calculate(&Pid_Course_V[i], Pid_Course_A[i].Output, Motor_Course[i].Data.Velocity);
                    Chassis_Info.Output.Angle[i] = Pid_Course_V[i].Output * a;
                }
                else
                {
                    PID_Calculate(&Pid_Course_A[i], Chassis_Info.Tune.zero[0][i] + Chassis_Info.Tune.Adjust_Angle[i], Motor_Course[i].Data.Angle);
                    Chassis_Info.Output.Angle[i] = PID_Calculate(&Pid_Course_V[i], Pid_Course_A[i].Output, Motor_Course[i].Data.Velocity);
                }
            }
            else if (Chassis_Info.Tune.State[i] == 1 || Chassis_Info.Tune.Last_State[i] == 1)
            {
                if (Chassis_Info.Tune.Grab[i] < 1)
                {
                    Chassis_Info.Tune.Angle[i] += 0.03f;
                    PID_Calculate(&Pid_Course_A[i], Chassis_Info.Tune.Angle[i], 0);
                    PID_Calculate(&Pid_Course_V[i], Pid_Course_A[i].Output, Motor_Course[i].Data.Velocity);
                    Chassis_Info.Output.Angle[i] = Pid_Course_V[i].Output * a;
                }
                else if (Chassis_Info.Tune.Grab[i] < 3)
                {
                    Chassis_Info.Tune.Angle[i] -= 0.03f;
                    PID_Calculate(&Pid_Course_A[i], Chassis_Info.Tune.Angle[i], 0);
                    PID_Calculate(&Pid_Course_V[i], Pid_Course_A[i].Output, Motor_Course[i].Data.Velocity);
                    Chassis_Info.Output.Angle[i] = Pid_Course_V[i].Output * a;
                    Chassis_Info.Tune.zero[2][i] = (Chassis_Info.Tune.zero[0][i] + Chassis_Info.Tune.zero[1][i]) / 2;
                    Chassis_Info.Tune.zero[0][i] = Chassis_Info.Tune.zero[2][i];
                }
                else
                {
                    PID_Calculate(&Pid_Course_A[i], Chassis_Info.Tune.zero[2][i] + Chassis_Info.Tune.Adjust_Angle[i], Motor_Course[i].Data.Angle);
                    Chassis_Info.Output.Angle[i] = PID_Calculate(&Pid_Course_V[i], Pid_Course_A[i].Output, Motor_Course[i].Data.Velocity);
                }
            }
        }
    }
    Chassis_Info.Tune.Last_State[FL] = HAL_GPIO_ReadPin(GPIOE, GPIO_PIN_9);
    Chassis_Info.Tune.Last_State[FB] = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_0);
    Chassis_Info.Tune.Last_State[RB] = HAL_GPIO_ReadPin(GPIOE, GPIO_PIN_13);
    Chassis_Info.Tune.Last_State[RL] = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_2);
    //校准模式下，用双环对使舵向在经过接近开关，获取零点
}

void State_Judge()
{

    if ((Referee_System_Info.robot_status.mains_power_chassis_output == 0) || (Referee_System_Info.robot_status.current_HP == 0))
    {
			Chassis_Info.Supercap.Supercap_Flag=false;
        Chassis_Info.Tune_Flag = false;
        for (int i = 0; i < 4; i++)
            Chassis_Info.Tune.Grab[i] = 0;
        Comm_Info.Chassis_Lost = true;
    }
    else
    {
        Comm_Info.Chassis_Lost = false;
    }
    //判断底盘是否断电

    if ((Referee_System_Info.robot_status.mains_power_gimbal_output == 0) || Referee_System_Info.robot_status.current_HP == 0)
        Comm_Info.Gimbal_Lost = true;
    else
        Comm_Info.Gimbal_Lost = false;
    //判断云台是否断电
    if (Chassis_Info.Supercap.Supercap_Flag == true)
    {
        Chassis_Info.Power_Max = 120;
        if ((fabs(INS_Info.Pitch_Angle) > 7.f) || (fabs(INS_Info.Roll_Angle) > 7.f))
            Chassis_Info.Power_Max = (Referee_System_Info.robot_status.chassis_power_limit + 300);
    }
    else
    {
        PID_Calculate(&Pid_PowerBuff, 60.f, Referee_System_Info.power_heat_data.buffer_energy);
        Chassis_Info.Power_Max = (Referee_System_Info.robot_status.chassis_power_limit - Pid_PowerBuff.Output);
    }
    //判断是否使用超级电容
    if (fabs(INS_Info.Pitch_Angle) > 7.f)
    {
        Chassis_Info.Slope.Cos[0] = arm_cos_f32(INS_Info.Pitch_Angle * DegreesToRadians);
        Chassis_Info.Slope.Sin[0] = arm_sin_f32(INS_Info.Pitch_Angle * DegreesToRadians);
    }
    else
    {
        Chassis_Info.Slope.Cos[0] = 1;
        Chassis_Info.Slope.Sin[0] = 0;
    }
    if (fabs(INS_Info.Roll_Angle) > 7.f)
    {
        Chassis_Info.Slope.Cos[1] = arm_cos_f32(INS_Info.Roll_Angle * DegreesToRadians);
        Chassis_Info.Slope.Sin[1] = arm_sin_f32(INS_Info.Roll_Angle * DegreesToRadians);
    }
    else
    {
        Chassis_Info.Slope.Cos[1] = 1;
        Chassis_Info.Slope.Sin[1] = 0;
    }
    Chassis_Info.Slope.K_angle[0] = (Chassis_Info.Slope.Cos[0] - Chassis_Info.Slope.Sin[0]) * (Chassis_Info.Slope.Cos[1] - Chassis_Info.Slope.Sin[1]);
    Chassis_Info.Slope.K_angle[1] = (Chassis_Info.Slope.Cos[0] + Chassis_Info.Slope.Sin[0]) * (Chassis_Info.Slope.Cos[1] - Chassis_Info.Slope.Sin[1]);
    Chassis_Info.Slope.K_angle[2] = (Chassis_Info.Slope.Cos[0] + Chassis_Info.Slope.Sin[0]) * (Chassis_Info.Slope.Cos[1] + Chassis_Info.Slope.Sin[1]);
    Chassis_Info.Slope.K_angle[3] = (Chassis_Info.Slope.Cos[0] - Chassis_Info.Slope.Sin[0]) * (Chassis_Info.Slope.Cos[1] + Chassis_Info.Slope.Sin[1]);
    //计算底盘倾斜角，从而重分配底盘前后轮功率
}

void Power_Ctrl()
{
    for (int i = 0; i < 4; i++)
        LowPassFilter1p_Update(&LPF_Current[0][i], Motor_Course[i].Data.Current);
    for (int i = 0; i < 4; i++)
        LowPassFilter1p_Update(&LPF_Current[1][i], Motor_Travel[i].Data.Current);

    for (int i = 0; i < 4; i++)
    {
        PowerCtrl_Info[0].Target.Omiga[i] = (Motor_Course[i].Data.Velocity);
        PowerCtrl_Info[0].Target.Torque[i] = ((LPF_Current[0][i].Output) * 4.577e-5);
        PowerCtrl_Info[0].Target.Omiga_2[i] = powf(PowerCtrl_Info[0].Target.Omiga[i], 2.f);
        PowerCtrl_Info[0].Target.Torque_2[i] = powf(PowerCtrl_Info[0].Target.Torque[i], 2.f);
        PowerCtrl_Info[0].Target.Power_In[i] = (PowerCtrl_Info[0].K1 * PowerCtrl_Info[0].Target.Torque_2[i] + PowerCtrl_Info[0].K2 * PowerCtrl_Info[0].Target.Omiga_2[i] + PowerCtrl_Info[0].Target.Omiga[i] / 9.55f * PowerCtrl_Info[0].Target.Torque[i]);

        PowerCtrl_Info[1].Target.Omiga[i] = (Motor_Travel[i].Data.Velocity);
        PowerCtrl_Info[1].Target.Torque[i] = ((LPF_Current[1][i].Output) * 4.577e-5);
        PowerCtrl_Info[1].Target.Omiga_2[i] = powf(PowerCtrl_Info[1].Target.Omiga[i], 2.f);
        PowerCtrl_Info[1].Target.Torque_2[i] = powf(PowerCtrl_Info[1].Target.Torque[i], 2.f);
        PowerCtrl_Info[1].Target.Power_In[i] = (PowerCtrl_Info[1].K1 * PowerCtrl_Info[1].Target.Torque_2[i] + PowerCtrl_Info[1].K2 * PowerCtrl_Info[1].Target.Omiga_2[i] + PowerCtrl_Info[1].Target.Omiga[i] / 9.55f * PowerCtrl_Info[1].Target.Torque[i]);
    }

    PowerCtrl_Info[0].Sum.Torque2_Sum = PowerCtrl_Info[0].Target.Torque_2[0] + PowerCtrl_Info[0].Target.Torque_2[1] + PowerCtrl_Info[0].Target.Torque_2[2] + PowerCtrl_Info[0].Target.Torque_2[3];
    PowerCtrl_Info[0].Sum.Omiga2_Sum = PowerCtrl_Info[0].Target.Omiga_2[0] + PowerCtrl_Info[0].Target.Omiga_2[1] + PowerCtrl_Info[0].Target.Omiga_2[2] + PowerCtrl_Info[0].Target.Omiga_2[3];
    PowerCtrl_Info[0].Sum.Power_Sum = PowerCtrl_Info[0].Target.Power_In[0] + PowerCtrl_Info[0].Target.Power_In[1] + PowerCtrl_Info[0].Target.Power_In[2] + PowerCtrl_Info[0].Target.Power_In[3] + PowerCtrl_Info[0].K3;
    PowerCtrl_Info[0].Power_Allin = PowerCtrl_Info[0].Sum.Power_Sum;
    PowerCtrl_Info[0].Power_Max = 0.8 * (Chassis_Info.Power_Max);
    VAL_LIMIT(PowerCtrl_Info[0].Power_Allin, -PowerCtrl_Info[0].Power_Max, PowerCtrl_Info[0].Power_Max);

    PowerCtrl_Info[1].Sum.Torque2_Sum = PowerCtrl_Info[1].Target.Torque_2[0] + PowerCtrl_Info[1].Target.Torque_2[1] + PowerCtrl_Info[1].Target.Torque_2[2] + PowerCtrl_Info[1].Target.Torque_2[3];
    PowerCtrl_Info[1].Sum.Omiga2_Sum = PowerCtrl_Info[1].Target.Omiga_2[0] + PowerCtrl_Info[1].Target.Omiga_2[1] + PowerCtrl_Info[1].Target.Omiga_2[2] + PowerCtrl_Info[1].Target.Omiga_2[3];
    PowerCtrl_Info[1].Sum.Power_Sum = PowerCtrl_Info[1].Target.Power_In[0] + PowerCtrl_Info[1].Target.Power_In[1] + PowerCtrl_Info[1].Target.Power_In[2] + PowerCtrl_Info[1].Target.Power_In[3] + PowerCtrl_Info[1].K3;
    PowerCtrl_Info[1].Power_Allin = PowerCtrl_Info[1].Sum.Power_Sum;
    PowerCtrl_Info[1].Power_Max = Chassis_Info.Power_Max - fabs(PowerCtrl_Info[0].Power_Allin); // f_Ramp_Calc(PowerCtrl_Info[1].Power_Max,Chassis_Info.Power_Max - fabs(PowerCtrl_Info[0].Power_Allin),1);

    VAL_LIMIT(PowerCtrl_Info[1].Power_Allin, -PowerCtrl_Info[1].Power_Max, PowerCtrl_Info[1].Power_Max);
    RLS_Power_Info.Data.U[0] = PowerCtrl_Info[0].Power_Allin + PowerCtrl_Info[1].Power_Allin;
    RLS_Power_Info.Data.Y[0] = Chassis_Info.Supercap.Chassis_Power;
    RLS_Power_Info.Data.X[0] = PowerCtrl_Info[0].Sum.Torque2_Sum;
    RLS_Power_Info.Data.X[1] = PowerCtrl_Info[0].Sum.Omiga2_Sum;
    RLS_Power_Info.Data.X[2] = PowerCtrl_Info[1].Sum.Torque2_Sum;
    RLS_Power_Info.Data.X[3] = PowerCtrl_Info[1].Sum.Omiga2_Sum;
    if (Chassis_Info.SuperCap_Update_Flag == true)
    {
//        if (Chassis_Info.Supercap.Grab < 5000.f && RLS_Power_Info.Data.E[0] > 10.f)
            RLS_Update(&RLS_Power_Info);
        Chassis_Info.Supercap.Grab++;
        PowerCtrl_Info[0].K1 = RLS_Power_Info.Data.W[0];
        PowerCtrl_Info[0].K2 = RLS_Power_Info.Data.W[1];
        PowerCtrl_Info[1].K1 = RLS_Power_Info.Data.W[2];
        PowerCtrl_Info[1].K2 = RLS_Power_Info.Data.W[3];
        Chassis_Info.SuperCap_Update_Flag = false;
    }

    PowerCtrl_Info[0].Sum.Err_Sum = fabsf(Pid_Course_V[FL].Err[0]) + fabsf(Pid_Course_V[FB].Err[0]) + fabsf(Pid_Course_V[RB].Err[0]) + fabsf(Pid_Course_V[RL].Err[0]);
    PowerCtrl_Info[1].Sum.Err_Sum = fabsf(Pid_Travel[FL].Err[0]) + fabsf(Pid_Travel[FB].Err[0]) + fabsf(Pid_Travel[RB].Err[0]) + fabsf(Pid_Travel[RL].Err[0]);

    for (int i = 0; i < 4; i++)
        PowerCtrl_Info[0].Err[i] = Pid_Course_V[i].Err[0];
    // 输入PID误差
    PowerCtrl_Info[0].Sum.Err_Sum = fabsf(PowerCtrl_Info[0].Err[FL]) + fabsf(PowerCtrl_Info[0].Err[FB]) + fabsf(PowerCtrl_Info[0].Err[RB]) + fabsf(PowerCtrl_Info[0].Err[RL]);
    // 计算PID误差和
    if (PowerCtrl_Info[0].Sum.Err_Sum > PowerCtrl_Info[0].Err_Upper)
        PowerCtrl_Info[0].K = 1;
    else if (PowerCtrl_Info[0].Sum.Err_Sum < PowerCtrl_Info[0].Err_Lower)
        PowerCtrl_Info[0].K = 0;
    else
        PowerCtrl_Info[0].K = (PowerCtrl_Info[0].Sum.Err_Sum - PowerCtrl_Info[0].Err_Lower) / (PowerCtrl_Info[0].Err_Upper - PowerCtrl_Info[0].Err_Lower);

    for (int i = 0; i < 4; i++)
        PowerCtrl_Info[1].Err[i] = Pid_Travel[i].Err[0];
    // 输入PID误差
    PowerCtrl_Info[1].Sum.Err_Sum = fabsf(PowerCtrl_Info[1].Err[FL]) + fabsf(PowerCtrl_Info[1].Err[FB]) + fabsf(PowerCtrl_Info[1].Err[RB]) + fabsf(PowerCtrl_Info[1].Err[RL]);
    // 计算PID误差和
    if (PowerCtrl_Info[1].Sum.Err_Sum > PowerCtrl_Info[1].Err_Upper)
        PowerCtrl_Info[1].K = 1;
    else if (PowerCtrl_Info[0].Sum.Err_Sum < PowerCtrl_Info[1].Err_Lower)
        PowerCtrl_Info[1].K = 0;
    else
        PowerCtrl_Info[1].K = (PowerCtrl_Info[1].Sum.Err_Sum - PowerCtrl_Info[1].Err_Lower) / (PowerCtrl_Info[1].Err_Upper - PowerCtrl_Info[1].Err_Lower);
    // 计算分配因子K

    for (int i = 0; i < 4; i++)
    {
        PowerCtrl_Info[0].Menbership[i] = (PowerCtrl_Info[0].K * (fabs(PowerCtrl_Info[0].Err[i]) / PowerCtrl_Info[0].Sum.Err_Sum) + (1 - PowerCtrl_Info[0].K) * (fabs(PowerCtrl_Info[0].Target.Power_In[i]) / PowerCtrl_Info[0].Sum.Power_Sum));
        VAL_LIMIT(PowerCtrl_Info[0].Menbership[i], 0, 1);
        PowerCtrl_Info[1].Menbership[i] = (PowerCtrl_Info[1].K * (fabs(PowerCtrl_Info[1].Err[i]) / PowerCtrl_Info[1].Sum.Err_Sum) + (1 - PowerCtrl_Info[1].K) * (fabs(PowerCtrl_Info[1].Target.Power_In[i]) / PowerCtrl_Info[1].Sum.Power_Sum));
        VAL_LIMIT(PowerCtrl_Info[1].Menbership[i], 0, 1);
        PowerCtrl_Info[0].Power_Limit[i] = PowerCtrl_Info[0].Menbership[i] * PowerCtrl_Info[0].Power_Max; // 港科大P分配
        PowerCtrl_Info[1].Power_Limit[i] = PowerCtrl_Info[1].Menbership[i] * PowerCtrl_Info[1].Power_Max; // 港科大P分配
    }

    if (PowerCtrl_Info[0].Sum.Power_Sum >= PowerCtrl_Info[0].Power_Max)
    {
        for (int i = 0; i < 4; i++)
        {
            PowerCtrl_Info[0].A = PowerCtrl_Info[0].K1;
            PowerCtrl_Info[0].B = PowerCtrl_Info[0].Target.Omiga[i] / 9.55f;
            PowerCtrl_Info[0].C = PowerCtrl_Info[0].Target.Omiga_2[i] * PowerCtrl_Info[0].K2 + PowerCtrl_Info[0].K3 - PowerCtrl_Info[0].Power_Limit[i];
            PowerCtrl_Info[0].Delta = powf(PowerCtrl_Info[0].B, 2.f) - 4 * PowerCtrl_Info[0].A * PowerCtrl_Info[0].C;
            if (isnan(PowerCtrl_Info[0].Delta) == 1 || isinf(PowerCtrl_Info[0].Delta) == 1 || (PowerCtrl_Info[0].Delta) < 0)
                PowerCtrl_Info[0].Delta = 0;
            if (PowerCtrl_Info[0].Delta >= 0)
            {
                PowerCtrl_Info[0].Sqrt = sqrtf(PowerCtrl_Info[0].Delta);
                //                PowerCtrl_Info[0].Torque[i] = FindMax((-PowerCtrl_Info[0].B + PowerCtrl_Info[0].Sqrt) / (2 * PowerCtrl_Info[0].A), (-PowerCtrl_Info[0].B - PowerCtrl_Info[0].Sqrt) / (2 * PowerCtrl_Info[0].A));
                //                if (Chassis_Info.Output.Angle[i] >= 0)
                //                    Chassis_Info.Output.Angle[i] = (fabs(PowerCtrl_Info[0].Torque[i]) / 1.907e-5);
                //                else
                //                    Chassis_Info.Output.Angle[i] = (-fabs(PowerCtrl_Info[0].Torque[i]) / 1.907e-5);
                if (Chassis_Info.Output.Angle[i] >= 0)
                {
                    PowerCtrl_Info[0].Torque[i] = (-PowerCtrl_Info[0].B + PowerCtrl_Info[0].Sqrt) / (2 * PowerCtrl_Info[0].A);
                    Chassis_Info.Output.Angle[i] = (PowerCtrl_Info[0].Torque[i] / 4.577e-5);
                }
                else
                {
                    PowerCtrl_Info[0].Torque[i] = (-PowerCtrl_Info[0].B + PowerCtrl_Info[0].Sqrt) / (2 * PowerCtrl_Info[0].A);
                    Chassis_Info.Output.Angle[i] = (PowerCtrl_Info[0].Torque[i] / 4.577e-5);
                }
            }
            else
            {
                if (Chassis_Info.Output.Angle[i] >= 0)
                {
                    PowerCtrl_Info[0].Torque[i] = (-PowerCtrl_Info[0].B) / (2 * PowerCtrl_Info[0].A);
                    Chassis_Info.Output.Angle[i] = (PowerCtrl_Info[0].Torque[i] / 4.577e-5);
                }
                else
                {
                    PowerCtrl_Info[0].Torque[i] = (-PowerCtrl_Info[0].B) / (2 * PowerCtrl_Info[0].A);
                    Chassis_Info.Output.Angle[i] = (PowerCtrl_Info[0].Torque[i] / 4.577e-5);
                }
            }
            if (Chassis_Info.Abs.Error[i] < 0.1)
                Chassis_Info.Output.Angle[i] = 0;
        }
    }
    else
        for (int i = 0; i < 4; i++)
            Chassis_Info.Output.Angle[i] = Pid_Course_V[i].Output;
    if (Referee_System_Info.power_heat_data.buffer_energy >= 20)
    {
        if (PowerCtrl_Info[1].Sum.Power_Sum >= PowerCtrl_Info[1].Power_Max)
        {
            for (int i = 0; i < 4; i++)
            {
                PowerCtrl_Info[1].A = PowerCtrl_Info[1].K1;
                PowerCtrl_Info[1].B = PowerCtrl_Info[1].Target.Omiga[i] / 9.55f;
                PowerCtrl_Info[1].C = PowerCtrl_Info[1].Target.Omiga_2[i] * PowerCtrl_Info[1].K2 + PowerCtrl_Info[1].K3 - PowerCtrl_Info[1].Power_Limit[i];
                PowerCtrl_Info[1].Delta = powf(PowerCtrl_Info[1].B, 2.f) - 4 * PowerCtrl_Info[1].A * PowerCtrl_Info[1].C;

                if (isnan(PowerCtrl_Info[1].Delta) == 1 || isinf(PowerCtrl_Info[1].Delta) == 1 || (PowerCtrl_Info[1].Delta) < 0)
                    PowerCtrl_Info[1].Delta = 0;
                if (PowerCtrl_Info[1].Delta >= 0)
                {
                    PowerCtrl_Info[1].Sqrt = sqrtf(PowerCtrl_Info[1].Delta);
                    if (Chassis_Info.Output.Wheelrpm[i] >= 0)
                    {
                        PowerCtrl_Info[1].Torque[i] = (-PowerCtrl_Info[1].B + PowerCtrl_Info[1].Sqrt) / (2 * PowerCtrl_Info[1].A);
                        Chassis_Info.Output.Wheelrpm[i] = (PowerCtrl_Info[1].Torque[i] * Chassis_Info.Slope.K_angle[i] / 4.577e-5);
                    }
                    else
                    {
                        PowerCtrl_Info[1].Torque[i] = (-PowerCtrl_Info[1].B - PowerCtrl_Info[1].Sqrt) / (2 * PowerCtrl_Info[1].A);
                        Chassis_Info.Output.Wheelrpm[i] = (PowerCtrl_Info[1].Torque[i] * Chassis_Info.Slope.K_angle[i] / 4.577e-5);
                    }
                }
                else
                {
                    if (Chassis_Info.Output.Wheelrpm[i] >= 0)
                    {
                        PowerCtrl_Info[1].Torque[i] = (-PowerCtrl_Info[1].B) / (2 * PowerCtrl_Info[1].A);
                        Chassis_Info.Output.Wheelrpm[i] = (PowerCtrl_Info[1].Torque[i] * Chassis_Info.Slope.K_angle[i] / 4.577e-5);
                    }
                    else
                    {
                        PowerCtrl_Info[1].Torque[i] = (-PowerCtrl_Info[1].B) / (2 * PowerCtrl_Info[1].A);
                        Chassis_Info.Output.Wheelrpm[i] = (PowerCtrl_Info[1].Torque[i] * Chassis_Info.Slope.K_angle[i] / 4.577e-5);
                    }
                }
            }
        }
        else
            for (int i = 0; i < 4; i++)
            {
                Chassis_Info.Output.Wheelrpm[i] = Pid_Travel[i].Output * Chassis_Info.Slope.K_angle[i] + Chassis_Info.Forward.Resistance[i];
            }
    }
    else
    {
			Chassis_Info.Supercap.Supercap_Flag=false;
        for (int i = 0; i < 4; i++)
            Chassis_Info.Output.Wheelrpm[i] = 0;
    }
}
///////////////////////////////////////
// text
/*
void PowerCtrl_Init(PowerCtrl_Typedef *PowerCtrl_Info)
{
    RLS_Init(&RLS_Power_Info, 6, 1, 0.99999, 1e-5);
    RLS_Power_Info.Data.W[0] = 0.03984197577336579;
    RLS_Power_Info.Data.W[1] = 0.09303280548886339;
    RLS_Power_Info.Data.W[2] = 0.7953097923442564;
    RLS_Power_Info.Data.W[3] = 0.09722566649917708;
    RLS_Power_Info.Data.W[4] = 0.05240462204706742;
    RLS_Power_Info.Data.W[5] = 0.46261083672493375;
}

static float Power_Limit_Control(float wheel_available_power, float wheel_consume_power)
{
    if (wheel_consume_power <= wheel_available_power)
    {
        // 无需功率控制
        return (1.0f);
    }
    else
    {
        // 功率分配因子计算
        return (wheel_available_power / wheel_consume_power);
    }
}

void PowerCtrl(PowerCtrl_Typedef *PowerCtrl_Info, PID_Info_TypeDef Pid[4], DJI_Motor_Info_Typedef Chassis_Motor[4])
{
    PowerCtrl_Info->Sum.Power_Sum = 0;
    PowerCtrl_Info->Sum.Omega_Sum = 0;
    PowerCtrl_Info->Sum.Current_Sum = 0;
    PowerCtrl_Info->Sum.Current2_Sum = 0;
    PowerCtrl_Info->Sum.Omega2_Sum = 0;
    PowerCtrl_Info->Sum.CV_Sum = 0;
    PowerCtrl_Info->Sum.Power_Available = PowerCtrl_Info->Power_Max;

    for (int i = 0; i < 4; i++)
    {
        PowerCtrl_Info->Omega[i] = Chassis_Motor[i].Data.velocity;
        PowerCtrl_Info->Current[i] = Pid[i].Output;
        PowerCtrl_Info->Sum.Current_Sum += PowerCtrl_Info->Current[i];
        PowerCtrl_Info->Sum.Omega_Sum += PowerCtrl_Info->Omega[i];
        PowerCtrl_Info->Sum.Current2_Sum += PowerCtrl_Info->Current[i] * PowerCtrl_Info->Current[i];
        PowerCtrl_Info->Sum.Omega2_Sum += PowerCtrl_Info->Omega[i] * PowerCtrl_Info->Omega[i];
        PowerCtrl_Info->Sum.CV_Sum += PowerCtrl_Info->Current[i] * PowerCtrl_Info->Omega[i];
        PowerCtrl_Info->Power_In[i] = PowerCtrl_Info->Param.K0 + PowerCtrl_Info->Param.K1 * PowerCtrl_Info->Current[i] + PowerCtrl_Info->Param.K2 * PowerCtrl_Info->Omega[i] + PowerCtrl_Info->Param.K3 * PowerCtrl_Info->Current[i] * PowerCtrl_Info->Omega[i] + PowerCtrl_Info->Param.K4 * PowerCtrl_Info->Current[i] * PowerCtrl_Info->Current[i] + PowerCtrl_Info->Param.K5 * PowerCtrl_Info->Omega[i] * PowerCtrl_Info->Omega[i];
        if (PowerCtrl_Info->Power_In[i] > 0)
            PowerCtrl_Info->Sum.Power_Sum += PowerCtrl_Info->Power_In[i];
        else
            PowerCtrl_Info->Sum.Power_Available += -PowerCtrl_Info->Power_In[i];
    }

    RLS_Power_Info.Data.X[0] = PowerCtrl_Info->Sum.Current_Sum;
    RLS_Power_Info.Data.X[1] = PowerCtrl_Info->Sum.Omega_Sum;
    RLS_Power_Info.Data.X[2] = PowerCtrl_Info->Sum.CV_Sum;
    RLS_Power_Info.Data.X[3] = PowerCtrl_Info->Sum.Current2_Sum;
    RLS_Power_Info.Data.X[4] = PowerCtrl_Info->Sum.Omega2_Sum;
    RLS_Power_Info.Data.X[5] = 1;

    RLS_Update(&RLS_Power_Info);
    PowerCtrl_Info->Param.K1 = RLS_Power_Info.Data.W[0];
    PowerCtrl_Info->Param.K2 = RLS_Power_Info.Data.W[1];
    PowerCtrl_Info->Param.K3 = RLS_Power_Info.Data.W[2];
    PowerCtrl_Info->Param.K4 = RLS_Power_Info.Data.W[3];
    PowerCtrl_Info->Param.K5 = RLS_Power_Info.Data.W[4];
    PowerCtrl_Info->Param.K0 = RLS_Power_Info.Data.W[5];
    RLS_Power_Info.Data.U[0] = PowerCtrl_Info->Sum.Power_Sum;
    RLS_Power_Info.Data.Y[0] = PowerCtrl_Info->Chassis_Power;

    PowerCtrl_Info->Row = Power_Limit_Control(PowerCtrl_Info->Sum.Power_Available, PowerCtrl_Info->Sum.Power_Sum);

    for (int i = 0; i < 4; i++)
    {
        if (PowerCtrl_Info->Sum.Power_Sum < PowerCtrl_Info->Power_Max)
        {
            PowerCtrl_Info->Output[i] = Pid[i].Output;
        }
        else
        {
            PowerCtrl_Info->Solve.A = PowerCtrl_Info->Param.K4;
            PowerCtrl_Info->Solve.B = PowerCtrl_Info->Param.K3 * PowerCtrl_Info->Omega[i] + PowerCtrl_Info->Param.K1;
            PowerCtrl_Info->Solve.C = -PowerCtrl_Info->Row * PowerCtrl_Info->Power_In[i] + PowerCtrl_Info->Param.K0 + PowerCtrl_Info->Param.K2 * PowerCtrl_Info->Omega[i] + PowerCtrl_Info->Param.K5 * PowerCtrl_Info->Omega[i] * PowerCtrl_Info->Omega[i];

            PowerCtrl_Info->Solve.Delta = PowerCtrl_Info->Solve.B * PowerCtrl_Info->Solve.B - 4 * PowerCtrl_Info->Solve.A * PowerCtrl_Info->Solve.C;
            if ((PowerCtrl_Info->Solve.Delta < 0) || (isinf(PowerCtrl_Info->Solve.Delta) == 1) || (isnan(PowerCtrl_Info->Solve.Delta) == 1))
            {
                PowerCtrl_Info->Solve.Delta = -1;
            }
            if (PowerCtrl_Info->Solve.Delta >= 0)
            {
                PowerCtrl_Info->Solve.Sqrt = sqrtf(PowerCtrl_Info->Solve.Delta);
                if (Pid[i].Output >= 0)
                {
                    PowerCtrl_Info->Torque[i] = (-PowerCtrl_Info->Solve.B + PowerCtrl_Info->Solve.Sqrt) / (2 * PowerCtrl_Info->Solve.A);
                }
                else
                {
                    PowerCtrl_Info->Torque[i] = (-PowerCtrl_Info->Solve.B - PowerCtrl_Info->Solve.Sqrt) / (2 * PowerCtrl_Info->Solve.A);
                }
            }
            else
            {
                PowerCtrl_Info->Torque[i] = 0;
            }
        }
    }
    PowerCtrl_Info->Solve.A = 0;
    PowerCtrl_Info->Solve.B = 0;
    PowerCtrl_Info->Solve.C = 0;
    for (int i = 0; i < 4; i++)
    {
        if (PowerCtrl_Info->Sum.Power_Sum < PowerCtrl_Info->Power_Max)
        {
            PowerCtrl_Info->Output[i] = Pid[i].Output;
        }
        else
        {
            PowerCtrl_Info->Solve.A += PowerCtrl_Info->Param.K4 * PowerCtrl_Info->Torque[i] * PowerCtrl_Info->Torque[i];
            PowerCtrl_Info->Solve.B += PowerCtrl_Info->Param.K3 * PowerCtrl_Info->Torque[i] * PowerCtrl_Info->Omega[i] + PowerCtrl_Info->Param.K1 * PowerCtrl_Info->Torque[i];
            PowerCtrl_Info->Solve.C += PowerCtrl_Info->Power_In[i] + PowerCtrl_Info->Param.K0 + PowerCtrl_Info->Param.K2 * PowerCtrl_Info->Omega[i] + PowerCtrl_Info->Param.K5 * PowerCtrl_Info->Omega[i] * PowerCtrl_Info->Omega[i];
        }
    }
    PowerCtrl_Info->Solve.Delta = PowerCtrl_Info->Solve.B * PowerCtrl_Info->Solve.B - 4 * PowerCtrl_Info->Solve.A * PowerCtrl_Info->Solve.C;
    if ((PowerCtrl_Info->Solve.Delta < 0) || (isinf(PowerCtrl_Info->Solve.Delta) == 1) || (isnan(PowerCtrl_Info->Solve.Delta) == 1))
    {
        PowerCtrl_Info->Solve.Delta = -1;
    }
    if (PowerCtrl_Info->Solve.Delta > 0)
    {
        PowerCtrl_Info->Solve.Sqrt = sqrtf(PowerCtrl_Info->Solve.Delta);
        if (PowerCtrl_Info->Solve.B <= 0)
        {
            PowerCtrl_Info->Eita = (-PowerCtrl_Info->Solve.B + PowerCtrl_Info->Solve.Sqrt) / (2 * PowerCtrl_Info->Solve.A);
        }
        else
        {
            PowerCtrl_Info->Eita = (-PowerCtrl_Info->Solve.B - PowerCtrl_Info->Solve.Sqrt) / (2 * PowerCtrl_Info->Solve.A);
        }
    }
    else if (PowerCtrl_Info->Solve.Delta == 0)
    {
        PowerCtrl_Info->Eita = -PowerCtrl_Info->Solve.B / (2 * PowerCtrl_Info->Solve.A);
    }
    else
    {
        PowerCtrl_Info->Eita = 0;
    }
    VAL_LIMIT(PowerCtrl_Info->Eita, 0, 1);

    for (int i = 0; i < 4; i++)
    {
        PowerCtrl_Info->Output[i] = PowerCtrl_Info->Torque[i] * PowerCtrl_Info->Eita;
    }
}
*/
/////////////////////////////////

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    /* Prevent unused argument(s) compilation warning */
    UNUSED(GPIO_Pin);
    if (GPIO_Pin == GPIO_PIN_9)
        Chassis_Info.Tune.State[FL] = HAL_GPIO_ReadPin(GPIOE, GPIO_PIN_9);
    if (GPIO_Pin == GPIO_PIN_0)
        Chassis_Info.Tune.State[FB] = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_0);
    if (GPIO_Pin == GPIO_PIN_13)
        Chassis_Info.Tune.State[RB] = HAL_GPIO_ReadPin(GPIOE, GPIO_PIN_13);

    if (GPIO_Pin == GPIO_PIN_2)
        Chassis_Info.Tune.State[RL] = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_2);

    /* NOTE: This function Should not be modified, when the callback is needed,
             the HAL_GPIO_EXTI_Callback could be implemented in the user file
     */
}
#endif