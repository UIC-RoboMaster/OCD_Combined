#ifndef CHASSIS_TASK_STEER
#define CHASSIS_TASK_STEER

#include "stdint.h"
#include "math.h"
#include "arm_math.h"
#include "pid.h"
#include "remote_control.h"
#include "ramp.h"
#include "motor.h"
#include "cmsis_os.h"
#include "Comm.h"
#include "string.h"
#include "gpio.h"
#include "tim.h"
#include "INS_Task.h"
#include "RLS.h"
#include "Referee_System.h"
#include "bsp_uart.h"
#include "Config.h"

typedef enum
{
    Travel_V,
    Course_A,
    Course_V,
    Vw_A,
    Vw_V,
    Spin_V,
    Tune_A,
    Tune_V,
    PID_PARAM_NUM,
} PID_PARAM_ENUM;

typedef enum
{
    SuperCap_OFF,
    SuperCap_ON,
    SuperCap_Mode_NUM
}
SuperCap_Mode_Typedef;

typedef enum
{
    Remain_50=0x01,
    Remain_30=0x02,
    Remain_15=0x04,
    Remain_5=0x08,
    Remain_1=0x10,
} RE_TYPE_ENUM;

typedef struct
{
    float theta;
    float Power_Max;
    float MidAngle;
	  float Last_MidAngle;
    int TextAngle;
	  int Mode_Grab;
    struct
    {
        float Vx;
        float Vy;
        float Vw;
		float Angle[4];
    } Raw;
    struct
    {
        float Vx;
        float Vy;
        float Vw;
        float Wheelrpm[4];
        float Angle[4];
        float Error[4];
        float Gimbal_Angle;
	      float Spin_V;
    } Target;
    struct
    {
        float Measure[4];
        float Input[4];
        float Error[4];
    } Abs;

    struct
    {
        int16_t Wheelrpm[4];
        int16_t Angle[4];
    } Output;

    struct
    {
        uint8_t Grab[4];
        uint8_t Last_State[4];
        uint8_t State[4];
        float Angle[4];
        float Adjust_Angle[4];
        float Record1[4];
        float Record2[4];
        float zero[3][4];
    } Tune;
    struct
    {
        float COS;
        float SIN;
    } Transform;
    struct
    {
        float Cos[2];
        float Sin[2];
        float K_angle[4];
	    float Force;
    } Slope;

    struct
    {
        SuperCap_Mode_Typedef Supercap_Mode;
        float Cap_Percent;
        float Chassis_Power;
        float Log_Error;
        float Target_Percent;
			  int16_t Grab;
        uint8_t Supercap_Flag;
		    uint8_t Remain_Power;
		
    } Supercap;
    struct
    {
        float Last_Target[4];
        float Err[4];
        float Output[4];
        float Resistance[4];
    } Forward;
    bool SuperCap_Update_Flag;
    bool Tune_Flag;
    bool Chassis_State;
    float K_Power;
    RE_TYPE_ENUM remaining_energy;
} Chassis_Info_Typedef;
typedef struct
{
    float K1;
    float K2;
    float K3;
  	float K4;

    float A;
    float B;
    float C;

    float Delta;
    float Sqrt;

    float K;
    float Power_Max;
    float PowerBuff_Max;
    float Power_Allin;
    float Power_Limit[4];
    float Menbership[4];
    float Torque[4];

    float Err_Upper;
    float Err_Lower;
    float Err[4];

    struct
    {
        float Torque2_Sum;
        float Omiga2_Sum;
        float Power_Sum;
        float Err_Sum;
			  float TO2_Sum;
        float Menbership_Sum;
    } Sum;
    struct
    {
        float Power_In[4];
        float Torque[4];
        float Omiga[4];
        float Torque_2[4];
        float Omiga_2[4];
    } Target;

} Power_Ctrl_Typedef;

// typedef struct
// {
//     struct
//     {
//         float A;
//         float B;
//         float C;

//         float Delta;
//         float Sqrt;
//     } Solve;

//     struct
//     {
//         float K0;
//         float K1;
//         float K2;
//         float K3;
//         float K4;
//         float K5;
//     } Param;

//     struct
//     {
//         float Power_Sum;
//         float Power_Available;
//         float Current_Sum;
//         float Omega_Sum;
//         float CV_Sum;
//         float Omega2_Sum;
//         float Current2_Sum;
//     } Sum;

//     bool Supercap_Flag;
//     float Row;
//     float Eita;

//     float Current[4];
//     float Power_In[4];
//     float Omega[4];
//     float Torque[4];
//     float Output[4];
//     float Chassis_Power;
//     float Power_Max;
// } PowerCtrl_Typedef;


    extern Chassis_Info_Typedef Chassis_Info;

#endif
