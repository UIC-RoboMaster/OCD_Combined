/**
 ******************************************************************************
 * @file           : Control_Task.c
 * @brief          : Control task
 * @author         : GrassFan Wang
 * @date           : 2025/01/22
 * @version        : v1.1
 ******************************************************************************
 * @attention      : None
 ******************************************************************************
 */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "Control_Task.h"
#include "INS_Task.h"
#include "remote_control.h"
#include "ramp.h"
#include "pid.h"
#include "Motor.h"
#include "arm_math.h"
#include "bsp_can.h"
#include "CAN_task.h"
#include "cmsis_os.h"
#include "Config.h"
#include "arm_math.h"
#include "math.h"
#include "lpf.h"
#include "bsp_uart.h"
#include "Referee_System.h"
#include "usart.h"
#include "bsp_adc.h"
#include "Image_Transmission.h"
#include "Detect_Task.h"

//float K11[6] = {0, -335.093849f, 388.247004f, -261.705171f, -4.786909f};
//float K12[6] = {0, 11.913007f, -19.097252f, -27.869721f, 0.229398f};
//float K13[6] = {0, -286.916709f, 279.280364f, -93.615669f, -10.878132f};
//float K14[6] = {0, -176.188368f, 179.677226f, -74.443160f, -7.822787f};
//float K15[6] = {0, -845.770422f, 937.924111f, -390.453533f, 74.242241f};
//float K16[6] = {0, -57.486378f, 65.641625f, -28.847290f, 6.291103f};
//float K21[6] = {0, 167.196203f, -110.612074f, -2.486970f, 29.049396f};
//float K22[6] = {0, 37.581096f, -37.571275f, 14.347333f, 2.380686f};
//float K23[6] = {0, -533.732691f, 591.828862f, -246.302314f, 46.736188f};
//float K24[6] = {0, -347.198699f, 383.583643f, -160.168770f, 32.447980f};
//float K25[6] = {0, 1826.383503f, -1777.972271f, 596.147064f, 68.403024f};
//float K26[6] = {0, 147.284782f, -145.649018f, 50.176714f, 1.330692f};

float K11[6] = {0,-344.130023f,397.724995f,-265.059481f,-4.941964f};
float K12[6] = {0,11.842778f,-18.891159f,-27.922778f,0.234829f};
float K13[6] = {0,-288.953787f,281.637253f,-94.596365f,-10.720163f};
float K14[6] = {0,-177.996259f,181.622915f,-75.159282f,-7.728459f};
float K15[6] = {0,-835.889683f,930.198548f,-389.150660f,74.543061f};
float K16[6] = {0,-58.542501f,66.926377f,-29.456008f,6.433743f};
float K21[6] = {0,178.165050f,-120.123702f,-0.177096f,29.334646f};
float K22[6] = {0,38.945329f,-38.984286f,14.882355f,2.371578f};
float K23[6] = {0,-527.320926f,586.755646f,-245.391894f,46.899771f};
float K24[6] = {0,-343.006363f,380.367381f,-159.679912f,32.616099f};
float K25[6] = {0,1840.588017f,-1794.197881f,602.816532f,67.365929f};
float K26[6] = {0,151.012003f,-149.438347f,51.534782f,1.364543f};


Control_Info_typedef Control_Info = {

	.L_Leg_Info = {
		.VMC = {
			.L5 = 0.161f,
			.L1 = 0.15f,
			.L4 = 0.15f,
			.L2 = 0.28f,
			.L3 = 0.28f,
			.Target_L0 = 0.15f,
		},
	},
	.R_Leg_Info = {
		.VMC = {
			.L5 = 0.161f,
			.L1 = 0.15f,
			.L4 = 0.15f,
			.L2 = 0.28f,
			.L3 = 0.28f,
			.Target_L0 = 0.15f,

		},
	},

};

Power_Info_Typedef Power_Info;
PID_Info_TypeDef PID_Yaw[2];
PID_Info_TypeDef PID_Leg_Coordinate;
PID_Info_TypeDef PID_Leg_length[2];
PID_Info_TypeDef PID_Spin;
PID_Info_TypeDef PID_Trigger;
PID_Info_TypeDef PID_Stool[2];
PID_Info_TypeDef PID_Yaw_Stool[2];
PID_Info_TypeDef PID_Roll;
PID_Info_TypeDef PID_Stool_Spin;
PID_Info_TypeDef PID_Fire_Single[2];

static float PID_Stool_pama[7] = {15, 0, 0, 0, 0, 2000, 10000};
static float PID_Yaw_Stool_P_pama[7] = {40, 0.f, 0.1f, 0, 0, 2000, 14000};
static float PID_Yaw_Stool_V_pama[7] = {25, 0, 1.f, 0, 0, 2000, 14000};
static float PID_Stool_Spin_pama[7] = {40, 0, 0.1, 0, 0, 2000, 14000};

static float PID_Yaw_P_pama[7] = {7.5f, 0.f, 0.f, 0, 0, 200, 500};
static float PID_Yaw_V_pama[7] = {0.23f, 0, 0.4f, 0, 0, 200, 70};

static float PID_Trigger_Param[7] = {15.f, 0.1f, 0.f, 0.f, 0.f, 5000.f, 10000.f};
static float PID_Leg_length_param[7] = {1500.f, 1.f, 200000.f, 0.8f, 0, 10, 200};
static float PID_Leg_Coordinate_param[7] = {300.f, 0.f, 20.0f, 0.f,0.f, 0.f, 100};
static float PID_Spin_Pama[7] = {10, 0, 1, 0, 0, 0, 6000};
static float PID_Fire_Single_P_Pama[7] = {40, 0.1, 0.1, 0, 0, 1000, 9500};
static float PID_Fire_Single_V_Pama[7] = {27, 0.1, 0.1, 0, 0, 1000, 9500};

float K[5];
bool Single_Flag;


int ui_self_id ;

void Vofa_JustFloat(float *_data, uint8_t _num);
const float BulletHeat17 = 10;

static void Control_Mode_Update();
static void Control_Init();
static void Control_Toggle();
static void VMC_Calculate();
static void Control_LQR_K_Update();
static void Control_Measure_Update();
static void Control_Target_Update();
static void Control_LQR_Stand_T_Balance_Tp_Calculate();
static void Control_Stool();
static void VMC_F_Tp_To_Joint_Calculate();
static void Control_YAW_Turn_Calculate();
static void Control_Fly_Calculate();
static void Control_Check_Fall();
static void Power_Control();
static void Control_Jump();
//static void Climb_10cm();
void Control_Task(void const *argument)
{
	/* USER CODE BEGIN Control_Task */
	TickType_t Control_Task_SysTick = 0;
	PID_Init(&PID_Stool[0], PID_POSITION, PID_Stool_pama);
	PID_Init(&PID_Stool[1], PID_POSITION, PID_Stool_pama);
	PID_Init(&PID_Yaw_Stool[0], PID_POSITION, PID_Yaw_Stool_P_pama);
	PID_Init(&PID_Yaw_Stool[1], PID_POSITION, PID_Yaw_Stool_V_pama);
	PID_Init(&PID_Yaw[0], PID_POSITION, PID_Yaw_P_pama);
	PID_Init(&PID_Yaw[1], PID_POSITION, PID_Yaw_V_pama);
	PID_Init(&PID_Trigger, PID_POSITION, PID_Trigger_Param);
	PID_Init(&PID_Leg_length[0], PID_POSITION, PID_Leg_length_param);
	PID_Init(&PID_Leg_length[1], PID_POSITION, PID_Leg_length_param);
	PID_Init(&PID_Leg_Coordinate, PID_POSITION, PID_Leg_Coordinate_param);
	PID_Init(&PID_Spin, PID_POSITION, PID_Spin_Pama);
	PID_Init(&PID_Stool_Spin, PID_POSITION, PID_Stool_Spin_pama);
  PID_Init(&PID_Fire_Single[0],PID_POSITION,PID_Fire_Single_P_Pama);
	PID_Init(&PID_Fire_Single[1],PID_POSITION,PID_Fire_Single_V_Pama);
	
	Control_Info.K_Stand = 1000;
	Control_Info.K_Turn = 800;
	/* Infinite loop */
	for (;;)
	{
		Control_Task_SysTick = osKernelSysTick();
		Batter_Low_Power();
		Control_Mode_Update();
		Control_Init();
		VMC_Calculate();
		Control_LQR_K_Update();
		Control_Measure_Update();
		Control_Target_Update();
		Control_Fly_Calculate();
		Control_Jump();
		//Climb_10cm();
		Control_LQR_Stand_T_Balance_Tp_Calculate();
		Control_YAW_Turn_Calculate();
		Power_Control();
		VMC_F_Tp_To_Joint_Calculate();
		Control_Stool();
		Control_Toggle();
		
		if(Referee_System_Info.game_status.game_progress == 4){
		
		Power_Info.Chassmis_Power_Sum += Power_Info.Chassmis_Power ;
		
    Power_Info.Power_20000J_Sum = 20000.f - Power_Info.Chassmis_Power_Sum /1000.f; 
    Power_Info.Power_20000J_Sum_Percent =  Power_Info.Power_20000J_Sum/20000.f * 100.f;
		}else{
		
		Power_Info.Power_20000J_Sum = 0;
		Power_Info.Power_20000J_Sum_Percent = 0;
		Power_Info.Chassmis_Power_Sum = 0;
		}
		
		if(Referee_System_Info.robot_status.robot_id == 3||Referee_System_Info.robot_status.robot_id == 4||Referee_System_Info.robot_status.robot_id == 5) 
		{		
	  	Control_Info.Robot_Color = 1; //红
	  	ui_self_id = 4;
		}
		else{
			
			Control_Info.Robot_Color = 0; //蓝
			ui_self_id = 104;
		}
		
		
		if(remote_ctrl.key.set.X == 1&&KeyBoard_Info.Flag.X == 0){ //打符
		
			Control_Info.Small_Buff_Flag = !Control_Info.Small_Buff_Flag ;
			
		if(Referee_System_Info.game_status.stage_remain_time <360&&Referee_System_Info.game_status.stage_remain_time>240){
		
		Control_Info.Small_Buff_Flag = !Control_Info.Small_Buff_Flag ;
		
		}else if(Referee_System_Info.game_status.stage_remain_time <240&&Referee_System_Info.game_status.stage_remain_time>0)	{
		
		Control_Info.Big_Buff_Flag = !Control_Info.Big_Buff_Flag;
		
		}else {
		
		Control_Info.Small_Buff_Flag = 0;
		Control_Info.Big_Buff_Flag = 0;
		
		}
		
		Control_Info.Single_Flag = !Control_Info.Single_Flag;
		
		KeyBoard_Info.Flag.X = 1;
		
	}else if(remote_ctrl.key.set.X == 0){
	
	KeyBoard_Info.Flag.X = 0;
	
	}
		
		// USART_Vofa_Justfloat_Transmit(Control_Info.L_Leg_Info.Support.FN,Control_Info.R_Leg_Info.Support.FN,0);
		 USART_Vofa_Justfloat_Transmit(Toggle_Motor.Data.Velocity,Control_Info.Tigger.Vision_IF_Fire,0);

		osDelay(1);
	}

	/* USER CODE END Control_Task */
}

static void Control_Mode_Update()
{

	if ((remote_ctrl.rc.s[0] == 1 && remote_ctrl.rc.s[1] == 1))
	{

		Control_Info.Control_Mode = Key_Board_Mode;
	}
	else
	{

		Control_Info.Control_Mode = Remote_Control_Mode;
		
	}
}

static void Control_Init()
{

	if (Control_Info.Control_Mode != Control_OFF)
	{

		if (Control_Info.Control_Mode == Remote_Control_Mode)
		{

			if (remote_ctrl.rc.s[1] == 3 || remote_ctrl.rc.s[1] == 1)
			{

				Control_Info.Init.Bagin_Init = 1;
			}
			else
			{

				Control_Info.Init.Bagin_Init = 0;
				if (Control_Info.Control_State == CHASSIS_BALANCE)
					Control_Info.Control_State = CHASSMIS_WEAK;
			}
		}
		else if (Control_Info.Control_Mode == Key_Board_Mode)
		{
			
			if (remote_ctrl.key.set.G == 1 && KeyBoard_Info.Flag.G == 0)
			{

				if (Control_Info.Control_State == CHASSIS_BALANCE)
					Control_Info.Control_State = CHASSMIS_WEAK;

				Control_Info.Init.Bagin_Init = !Control_Info.Init.Bagin_Init;
				KeyBoard_Info.Flag.G = 1;
			}
			else if (remote_ctrl.key.set.G == 0)
				KeyBoard_Info.Flag.G = 0;
			
			
		}
		
	}
	else
	{
		Control_Info.Init.Bagin_Init = 0;
		Control_Info.Control_State = CHASSMIS_WEAK;
	}

	Control_Check_Fall();

	Control_Info.Last2_Wheel_Hug_Motor_L_Currunt = Control_Info.Last1_Wheel_Hug_Motor_L_Currunt;
	Control_Info.Last1_Wheel_Hug_Motor_L_Currunt = Wheel_Hug_Motor[0].Data.Current;
	Control_Info.L_Currunt_err = Control_Info.Last2_Wheel_Hug_Motor_L_Currunt - Control_Info.Last1_Wheel_Hug_Motor_L_Currunt;
	Control_Info.Last2_Wheel_Hug_Motor_R_Currunt = Control_Info.Last1_Wheel_Hug_Motor_R_Currunt;
	Control_Info.Last1_Wheel_Hug_Motor_R_Currunt = Wheel_Hug_Motor[1].Data.Current;
	Control_Info.R_Currunt_err = Control_Info.Last2_Wheel_Hug_Motor_R_Currunt - Control_Info.Last1_Wheel_Hug_Motor_R_Currunt;

	if (Referee_System_Info.robot_status.mains_power_chassis_output == 0)
	{

		Control_Info.Control_State = CHASSMIS_WEAK;
		Control_Info.Init.Joint_Init.Joint_Reduction_Flag[0] = 0;
		Control_Info.Init.Joint_Init.Joint_Reduction_Flag[1] = 0;
		Control_Info.Init.Joint_Init.Joint_Reduction_Flag[2] = 0;
		Control_Info.Init.Joint_Init.Joint_Reduction_Flag[3] = 0;
		Control_Info.Init.IF_Joint_Init = 0;
		Control_Info.Init.Balance_Init.IF_Balance_Init = 0;
		Control_Info.Init.Yaw_Init.IF_Yaw_Init = 0;
		Control_Info.Init.Yaw_Init.Yaw_Right_Cnt = 0;
		Control_Info.Init.Velocity_Init.IF_Velocity_Init = 0;
		Control_Info.Init.Velocity_Init.Velocity_Cnt = 0;
	}
	else if (Referee_System_Info.robot_status.mains_power_chassis_output == 1)
	{

		if (Control_Info.Init.Bagin_Init == 1 && Control_Info.Control_State == CHASSMIS_WEAK)
		{

			if (Control_Info.Init.IF_Joint_Init == 0)
			{

				if (DM_8009_Motor[0].Data.Position > -0.64f)
					Control_Info.Init.Joint_Init.Joint_Reduction_Flag[0] = 1;
				else
					Control_Info.Init.Joint_Init.Joint_Reduction_Flag[0] = 0;
				if (DM_8009_Motor[1].Data.Position < 0.64f)
					Control_Info.Init.Joint_Init.Joint_Reduction_Flag[1] = 1;
				else
					Control_Info.Init.Joint_Init.Joint_Reduction_Flag[1] = 0;
				if (DM_8009_Motor[2].Data.Position < 0.64f)
					Control_Info.Init.Joint_Init.Joint_Reduction_Flag[2] = 1;
				else
					Control_Info.Init.Joint_Init.Joint_Reduction_Flag[2] = 0;
				if (DM_8009_Motor[3].Data.Position > -0.64f)
					Control_Info.Init.Joint_Init.Joint_Reduction_Flag[3] = 1;
				else
					Control_Info.Init.Joint_Init.Joint_Reduction_Flag[3] = 0;

				if (Control_Info.Init.Joint_Init.Joint_Reduction_Flag[0] + Control_Info.Init.Joint_Init.Joint_Reduction_Flag[1] + Control_Info.Init.Joint_Init.Joint_Reduction_Flag[2] + Control_Info.Init.Joint_Init.Joint_Reduction_Flag[3] == 4)

					Control_Info.Init.IF_Joint_Init = 1;
				else
					Control_Info.Init.IF_Joint_Init = 0;
			}
			else if (Control_Info.Init.IF_Joint_Init == 1)
			{

				if (Control_Info.Init.Yaw_Init.IF_Yaw_Init == 0)
				{

					if (Control_Info.Yaw_Err > 5.f)
					{

						Control_Info.Init.Yaw_Init.IF_Yaw_Init = 0;
						
					}
					else
					{

						Control_Info.Init.Yaw_Init.Yaw_Right_Cnt++;
						if (Control_Info.Init.Yaw_Init.Yaw_Right_Cnt > 100)
						{

							Control_Info.Init.Yaw_Init.IF_Yaw_Init = 1;
							Control_Info.Init.Yaw_Init.Yaw_Right_Cnt = 0;
							
						}
					}
				}
				else if (Control_Info.Init.Yaw_Init.IF_Yaw_Init == 1)
				{

					if (Control_Info.Init.Balance_Init.IF_Balance_Init == 0)
					{

						if (fabsf(INS_Info.Pitch_Angle) > 7.f)
						{

							Control_Info.Init.Balance_Init.IF_Balance_Init = 0;
						}
						else
						{

							Control_Info.Init.Balance_Init.Balance_Number_Cnt++;

							if (Control_Info.L_Currunt_err == 0 || Control_Info.R_Currunt_err == 0)
							{

								if (Control_Info.Init.Balance_Init.Balance_Number_Cnt > 1800)
								{

									Control_Info.Init.Balance_Init.Balance_Number_Cnt = 0;
									Control_Info.Init.Balance_Init.IF_Balance_Init = 1;
									
								}
							}
							else
							{

								if (Control_Info.Init.Balance_Init.Balance_Number_Cnt > 400)
								{

									Control_Info.Init.Balance_Init.Balance_Number_Cnt = 0;
									Control_Info.Init.Balance_Init.IF_Balance_Init = 1;
									
								}
							}
						}
					}
					else if (Control_Info.Init.Balance_Init.IF_Balance_Init == 1)
					{

						Control_Info.Control_State = CHASSIS_BALANCE;
						
					}
				}
			}
		}
	}
	if (Control_Info.Init.Bagin_Init == 0 && Control_Info.Control_State == CHASSMIS_WEAK)
	{

		Control_Info.Init.Joint_Init.Joint_Reduction_Flag[0] = 0;
		Control_Info.Init.Joint_Init.Joint_Reduction_Flag[1] = 0;
		Control_Info.Init.Joint_Init.Joint_Reduction_Flag[2] = 0;
		Control_Info.Init.Joint_Init.Joint_Reduction_Flag[3] = 0;
		Control_Info.Init.IF_Joint_Init = 0;
		Control_Info.Init.Balance_Init.IF_Balance_Init = 0;
		Control_Info.Init.Yaw_Init.IF_Yaw_Init = 0;
		Control_Info.Init.Yaw_Init.Yaw_Right_Cnt = 0;
		Control_Info.Init.Velocity_Init.IF_Velocity_Init = 0;
		Control_Info.Init.Velocity_Init.Velocity_Cnt = 0;
		
	}
}

static void Control_Check_Fall()
{

	if (Control_Info.Control_State == CHASSIS_BALANCE)
	{
		if (Control_Info.Control_Stool_Flag == 0)
		{

			if (fabsf(INS_Info.Pitch_Angle) > 10.f)
				Control_Info.Fall.Cnt++;

			if (Control_Info.Fall.Cnt > 200)
			{

				Control_Info.Fall.Flag = 1;
				Control_Info.Init.Bagin_Init = 0;
				Control_Info.Control_State = CHASSMIS_WEAK;
				Control_Info.Fall.Cnt = 0;
				
			}
		}
	}

	if (Control_Info.Fall.Flag == 1)
	{

		Control_Info.Fall.Cnt++;
		Control_Info.Init.Bagin_Init = 0;
		if (Control_Info.Fall.Cnt > 500)
		{
			Control_Info.Init.Bagin_Init = 1;
			Control_Info.Fall.Flag = 0;
			Control_Info.Fall.Cnt = 0;
			
		}
	}
}

static void VMC_Calculate()
{

	
	Control_Info.L_Leg_Info.VMC.Phi1 = (3.141593f + 0.64f) + (DM_8009_Motor[0].Data.Position);
	Control_Info.L_Leg_Info.VMC.Phi4 = DM_8009_Motor[1].Data.Position - 0.64f;
	Control_Info.L_Leg_Info.VMC.Phi1_dot = DM_8009_Motor[0].Data.Velocity;
	Control_Info.L_Leg_Info.VMC.Phi4_dot = DM_8009_Motor[1].Data.Velocity;
	if (fabsf(Control_Info.L_Leg_Info.VMC.Phi1_dot) < 0.04f)
		Control_Info.L_Leg_Info.VMC.Phi1_dot = 0;
	if (fabsf(Control_Info.L_Leg_Info.VMC.Phi4_dot) < 0.04f)
		Control_Info.L_Leg_Info.VMC.Phi4_dot = 0;

	Control_Info.R_Leg_Info.VMC.Phi1 = (3.141593f + 0.64f) + (DM_8009_Motor[3].Data.Position);
	Control_Info.R_Leg_Info.VMC.Phi4 = DM_8009_Motor[2].Data.Position - 0.64f;
	Control_Info.R_Leg_Info.VMC.Phi1_dot = DM_8009_Motor[3].Data.Velocity;
	Control_Info.R_Leg_Info.VMC.Phi4_dot = DM_8009_Motor[2].Data.Velocity;
	if (fabsf(Control_Info.R_Leg_Info.VMC.Phi1_dot) < 0.04f)
		Control_Info.R_Leg_Info.VMC.Phi1_dot = 0;
	if (fabsf(Control_Info.R_Leg_Info.VMC.Phi4_dot) < 0.04f)
		Control_Info.R_Leg_Info.VMC.Phi4_dot = 0;

	Control_Info.L_Leg_Info.VMC.X_B = Control_Info.L_Leg_Info.VMC.L1 * arm_cos_f32(Control_Info.L_Leg_Info.VMC.Phi1);
	Control_Info.L_Leg_Info.VMC.Y_B = Control_Info.L_Leg_Info.VMC.L1 * arm_sin_f32(Control_Info.L_Leg_Info.VMC.Phi1);
	Control_Info.L_Leg_Info.VMC.X_D = Control_Info.L_Leg_Info.VMC.L5 + Control_Info.L_Leg_Info.VMC.L4 * arm_cos_f32(Control_Info.L_Leg_Info.VMC.Phi4);
	Control_Info.L_Leg_Info.VMC.Y_D = Control_Info.L_Leg_Info.VMC.L4 * arm_sin_f32(Control_Info.L_Leg_Info.VMC.Phi4);
	Control_Info.L_Leg_Info.VMC.A0 = 2 * Control_Info.L_Leg_Info.VMC.L2 * (Control_Info.L_Leg_Info.VMC.X_D - Control_Info.L_Leg_Info.VMC.X_B);
	Control_Info.L_Leg_Info.VMC.B0 = 2 * Control_Info.L_Leg_Info.VMC.L2 * (Control_Info.L_Leg_Info.VMC.Y_D - Control_Info.L_Leg_Info.VMC.Y_B);
	Control_Info.L_Leg_Info.VMC.C0 = Control_Info.L_Leg_Info.VMC.L2 * Control_Info.L_Leg_Info.VMC.L2 + (Control_Info.L_Leg_Info.VMC.X_D - Control_Info.L_Leg_Info.VMC.X_B) * (Control_Info.L_Leg_Info.VMC.X_D - Control_Info.L_Leg_Info.VMC.X_B) +
									 (Control_Info.L_Leg_Info.VMC.Y_D - Control_Info.L_Leg_Info.VMC.Y_B) * (Control_Info.L_Leg_Info.VMC.Y_D - Control_Info.L_Leg_Info.VMC.Y_B) - Control_Info.L_Leg_Info.VMC.L3 * Control_Info.L_Leg_Info.VMC.L3;
	arm_sqrt_f32(Control_Info.L_Leg_Info.VMC.A0 * Control_Info.L_Leg_Info.VMC.A0 + Control_Info.L_Leg_Info.VMC.B0 * Control_Info.L_Leg_Info.VMC.B0 - Control_Info.L_Leg_Info.VMC.C0 * Control_Info.L_Leg_Info.VMC.C0, &Control_Info.L_Leg_Info.VMC.sqrt_A2_B2_C2);
	Control_Info.L_Leg_Info.VMC.Phi2 = 2 * atan2f(Control_Info.L_Leg_Info.VMC.B0 + Control_Info.L_Leg_Info.VMC.sqrt_A2_B2_C2, Control_Info.L_Leg_Info.VMC.A0 + Control_Info.L_Leg_Info.VMC.C0);
	Control_Info.L_Leg_Info.VMC.X_C = Control_Info.L_Leg_Info.VMC.X_B + Control_Info.L_Leg_Info.VMC.L2 * arm_cos_f32(Control_Info.L_Leg_Info.VMC.Phi2);
	Control_Info.L_Leg_Info.VMC.Y_C = Control_Info.L_Leg_Info.VMC.Y_B + Control_Info.L_Leg_Info.VMC.L2 * arm_sin_f32(Control_Info.L_Leg_Info.VMC.Phi2);
	Control_Info.L_Leg_Info.VMC.Phi3 = atan2f(Control_Info.L_Leg_Info.VMC.Y_C - Control_Info.L_Leg_Info.VMC.Y_D, Control_Info.L_Leg_Info.VMC.X_C - Control_Info.L_Leg_Info.VMC.X_D);
	arm_sqrt_f32((Control_Info.L_Leg_Info.VMC.X_C - (Control_Info.L_Leg_Info.VMC.L5 / 2)) * (Control_Info.L_Leg_Info.VMC.X_C - (Control_Info.L_Leg_Info.VMC.L5 / 2)) + Control_Info.L_Leg_Info.VMC.Y_C * Control_Info.L_Leg_Info.VMC.Y_C, &Control_Info.L_Leg_Info.VMC.L0);
	Control_Info.L_Leg_Info.VMC.Phi0 = atan2f(Control_Info.L_Leg_Info.VMC.Y_C, Control_Info.L_Leg_Info.VMC.X_C - (Control_Info.L_Leg_Info.VMC.L5 / 2));
	Control_Info.L_Leg_Info.VMC.Phi0_dot = (Control_Info.L_Leg_Info.VMC.Phi0 - Control_Info.L_Leg_Info.VMC.Last_Phi0) / 0.001f;
	Control_Info.L_Leg_Info.VMC.Last_Phi0 = Control_Info.L_Leg_Info.VMC.Phi0;

	float Phi1_2, Phi3, Phi2, Sin_Phi2_3, Phi3_4;

	Phi1_2 = Control_Info.L_Leg_Info.VMC.Phi1 - Control_Info.L_Leg_Info.VMC.Phi2;
	Phi3 = Control_Info.L_Leg_Info.VMC.Phi3;
	Phi2 = Control_Info.L_Leg_Info.VMC.Phi2;
	Phi3_4 = Control_Info.L_Leg_Info.VMC.Phi3 - Control_Info.L_Leg_Info.VMC.Phi4;

	Sin_Phi2_3 = arm_sin_f32(Control_Info.L_Leg_Info.VMC.Phi2 - Control_Info.L_Leg_Info.VMC.Phi3);

	Control_Info.L_Leg_Info.VMC.X_C_dot = ((0.15f * arm_sin_f32(Phi1_2) * arm_sin_f32(Phi3)) / (Sin_Phi2_3)) * Control_Info.L_Leg_Info.VMC.Phi1_dot + ((0.15f * arm_sin_f32(Phi3_4) * arm_sin_f32(Phi2)) / (Sin_Phi2_3)) * Control_Info.L_Leg_Info.VMC.Phi4_dot;
	Control_Info.L_Leg_Info.VMC.Y_C_dot = -((0.15f * arm_sin_f32(Phi1_2) * arm_cos_f32(Phi3)) / (Sin_Phi2_3)) * Control_Info.L_Leg_Info.VMC.Phi1_dot + -((0.15f * arm_sin_f32(Phi3_4) * arm_cos_f32(Phi2)) / (Sin_Phi2_3)) * Control_Info.L_Leg_Info.VMC.Phi4_dot;

	Control_Info.L_Leg_Info.VMC.Phi0_dot = (Control_Info.L_Leg_Info.VMC.X_C_dot * arm_cos_f32(1.5707965f - Control_Info.L_Leg_Info.VMC.Phi0) + Control_Info.L_Leg_Info.VMC.Y_C_dot * arm_sin_f32(1.5707965f - Control_Info.L_Leg_Info.VMC.Phi0)) / Control_Info.L_Leg_Info.VMC.L0;

	Control_Info.R_Leg_Info.VMC.X_B = Control_Info.R_Leg_Info.VMC.L1 * arm_cos_f32(Control_Info.R_Leg_Info.VMC.Phi1);
	Control_Info.R_Leg_Info.VMC.Y_B = Control_Info.R_Leg_Info.VMC.L1 * arm_sin_f32(Control_Info.R_Leg_Info.VMC.Phi1);
	Control_Info.R_Leg_Info.VMC.X_D = Control_Info.R_Leg_Info.VMC.L5 + Control_Info.R_Leg_Info.VMC.L4 * arm_cos_f32(Control_Info.R_Leg_Info.VMC.Phi4);
	Control_Info.R_Leg_Info.VMC.Y_D = Control_Info.R_Leg_Info.VMC.L4 * arm_sin_f32(Control_Info.R_Leg_Info.VMC.Phi4);
	Control_Info.R_Leg_Info.VMC.A0 = 2 * Control_Info.R_Leg_Info.VMC.L2 * (Control_Info.R_Leg_Info.VMC.X_D - Control_Info.R_Leg_Info.VMC.X_B);
	Control_Info.R_Leg_Info.VMC.B0 = 2 * Control_Info.R_Leg_Info.VMC.L2 * (Control_Info.R_Leg_Info.VMC.Y_D - Control_Info.R_Leg_Info.VMC.Y_B);
	Control_Info.R_Leg_Info.VMC.C0 = Control_Info.R_Leg_Info.VMC.L2 * Control_Info.R_Leg_Info.VMC.L2 + (Control_Info.R_Leg_Info.VMC.X_D - Control_Info.R_Leg_Info.VMC.X_B) * (Control_Info.R_Leg_Info.VMC.X_D - Control_Info.R_Leg_Info.VMC.X_B) +
									 (Control_Info.R_Leg_Info.VMC.Y_D - Control_Info.R_Leg_Info.VMC.Y_B) * (Control_Info.R_Leg_Info.VMC.Y_D - Control_Info.R_Leg_Info.VMC.Y_B) - Control_Info.R_Leg_Info.VMC.L3 * Control_Info.R_Leg_Info.VMC.L3;
	arm_sqrt_f32(Control_Info.R_Leg_Info.VMC.A0 * Control_Info.R_Leg_Info.VMC.A0 + Control_Info.R_Leg_Info.VMC.B0 * Control_Info.R_Leg_Info.VMC.B0 - Control_Info.R_Leg_Info.VMC.C0 * Control_Info.R_Leg_Info.VMC.C0, &Control_Info.R_Leg_Info.VMC.sqrt_A2_B2_C2);
	Control_Info.R_Leg_Info.VMC.Phi2 = 2 * atan2f(Control_Info.R_Leg_Info.VMC.B0 + Control_Info.R_Leg_Info.VMC.sqrt_A2_B2_C2, Control_Info.R_Leg_Info.VMC.A0 + Control_Info.R_Leg_Info.VMC.C0);
	Control_Info.R_Leg_Info.VMC.X_C = Control_Info.R_Leg_Info.VMC.X_B + Control_Info.R_Leg_Info.VMC.L2 * arm_cos_f32(Control_Info.R_Leg_Info.VMC.Phi2);
	Control_Info.R_Leg_Info.VMC.Y_C = Control_Info.R_Leg_Info.VMC.Y_B + Control_Info.R_Leg_Info.VMC.L2 * arm_sin_f32(Control_Info.R_Leg_Info.VMC.Phi2);
	Control_Info.R_Leg_Info.VMC.Phi3 = atan2f(Control_Info.R_Leg_Info.VMC.Y_C - Control_Info.R_Leg_Info.VMC.Y_D, Control_Info.R_Leg_Info.VMC.X_C - Control_Info.R_Leg_Info.VMC.X_D);
	arm_sqrt_f32((Control_Info.R_Leg_Info.VMC.X_C - (Control_Info.R_Leg_Info.VMC.L5 / 2)) * (Control_Info.R_Leg_Info.VMC.X_C - (Control_Info.R_Leg_Info.VMC.L5 / 2)) + Control_Info.R_Leg_Info.VMC.Y_C * Control_Info.R_Leg_Info.VMC.Y_C, &Control_Info.R_Leg_Info.VMC.L0);
	Control_Info.R_Leg_Info.VMC.Phi0 = atan2f(Control_Info.R_Leg_Info.VMC.Y_C, Control_Info.R_Leg_Info.VMC.X_C - (Control_Info.R_Leg_Info.VMC.L5 / 2));
	Control_Info.R_Leg_Info.VMC.Phi0_dot = (Control_Info.R_Leg_Info.VMC.Phi0 - Control_Info.R_Leg_Info.VMC.Last_Phi0) / 0.001f;
	Control_Info.R_Leg_Info.VMC.Last_Phi0 = Control_Info.R_Leg_Info.VMC.Phi0;

	Phi1_2 = Control_Info.R_Leg_Info.VMC.Phi1 - Control_Info.R_Leg_Info.VMC.Phi2;
	Phi3 = Control_Info.R_Leg_Info.VMC.Phi3;
	Phi2 = Control_Info.R_Leg_Info.VMC.Phi2;
	Phi3_4 = Control_Info.R_Leg_Info.VMC.Phi3 - Control_Info.R_Leg_Info.VMC.Phi4;
	Sin_Phi2_3 = arm_sin_f32(Control_Info.R_Leg_Info.VMC.Phi2 - Control_Info.R_Leg_Info.VMC.Phi3);

	Control_Info.R_Leg_Info.VMC.X_C_dot = ((0.15f * arm_sin_f32(Phi1_2) * arm_sin_f32(Phi3)) / (Sin_Phi2_3)) * Control_Info.R_Leg_Info.VMC.Phi1_dot + ((0.15f * arm_sin_f32(Phi3_4) * arm_sin_f32(Phi2)) / (Sin_Phi2_3)) * Control_Info.R_Leg_Info.VMC.Phi4_dot;

	Control_Info.R_Leg_Info.VMC.Y_C_dot = -((0.15f * arm_sin_f32(Phi1_2) * arm_cos_f32(Phi3)) / (Sin_Phi2_3)) * Control_Info.R_Leg_Info.VMC.Phi1_dot + -((0.15f * arm_sin_f32(Phi3_4) * arm_cos_f32(Phi2)) / (Sin_Phi2_3)) * Control_Info.R_Leg_Info.VMC.Phi4_dot;

	Control_Info.R_Leg_Info.VMC.Phi0_dot = (Control_Info.R_Leg_Info.VMC.X_C_dot * arm_cos_f32(Control_Info.R_Leg_Info.VMC.Phi0 - 1.5707965f) + Control_Info.R_Leg_Info.VMC.Y_C_dot * arm_sin_f32(Control_Info.R_Leg_Info.VMC.Phi0 - 1.5707965f)) / Control_Info.R_Leg_Info.VMC.L0;


}

void Control_LQR_K_Update()
{

	float L0;
	L0 = Control_Info.L_Leg_Info.VMC.L0;
	Control_Info.L_Leg_Info.LQR_K[0][0] = K11[1] * powf(L0, 3) + K11[2] * powf(L0, 2) + K11[3] * L0 + K11[4];
	Control_Info.L_Leg_Info.LQR_K[0][1] = K12[1] * powf(L0, 3) + K12[2] * powf(L0, 2) + K12[3] * L0 + K12[4];
	Control_Info.L_Leg_Info.LQR_K[0][2] = K13[1] * powf(L0, 3) + K13[2] * powf(L0, 2) + K13[3] * L0 + K13[4];
	Control_Info.L_Leg_Info.LQR_K[0][3] = K14[1] * powf(L0, 3) + K14[2] * powf(L0, 2) + K14[3] * L0 + K14[4];
	Control_Info.L_Leg_Info.LQR_K[0][4] = K15[1] * powf(L0, 3) + K15[2] * powf(L0, 2) + K15[3] * L0 + K15[4];
	Control_Info.L_Leg_Info.LQR_K[0][5] = K16[1] * powf(L0, 3) + K16[2] * powf(L0, 2) + K16[3] * L0 + K16[4];

	Control_Info.L_Leg_Info.LQR_K[1][0] = K21[1] * powf(L0, 3) + K21[2] * powf(L0, 2) + K21[3] * L0 + K21[4];
	Control_Info.L_Leg_Info.LQR_K[1][1] = K22[1] * powf(L0, 3) + K22[2] * powf(L0, 2) + K22[3] * L0 + K22[4];
	Control_Info.L_Leg_Info.LQR_K[1][2] = K23[1] * powf(L0, 3) + K23[2] * powf(L0, 2) + K23[3] * L0 + K23[4];
	Control_Info.L_Leg_Info.LQR_K[1][3] = K24[1] * powf(L0, 3) + K24[2] * powf(L0, 2) + K24[3] * L0 + K24[4];
	Control_Info.L_Leg_Info.LQR_K[1][4] = K25[1] * powf(L0, 3) + K25[2] * powf(L0, 2) + K25[3] * L0 + K25[4];
	Control_Info.L_Leg_Info.LQR_K[1][5] = K26[1] * powf(L0, 3) + K26[2] * powf(L0, 2) + K26[3] * L0 + K26[4];

	float L1;
	L1 = Control_Info.R_Leg_Info.VMC.L0;
	Control_Info.R_Leg_Info.LQR_K[0][0] = K11[1] * powf(L1, 3) + K11[2] * powf(L1, 2) + K11[3] * L1 + K11[4];
	Control_Info.R_Leg_Info.LQR_K[0][1] = K12[1] * powf(L1, 3) + K12[2] * powf(L1, 2) + K12[3] * L1 + K12[4];
	Control_Info.R_Leg_Info.LQR_K[0][2] = K13[1] * powf(L1, 3) + K13[2] * powf(L1, 2) + K13[3] * L1 + K13[4];
	Control_Info.R_Leg_Info.LQR_K[0][3] = K14[1] * powf(L1, 3) + K14[2] * powf(L1, 2) + K14[3] * L1 + K14[4];
	Control_Info.R_Leg_Info.LQR_K[0][4] = K15[1] * powf(L1, 3) + K15[2] * powf(L1, 2) + K15[3] * L1 + K15[4];
	Control_Info.R_Leg_Info.LQR_K[0][5] = K16[1] * powf(L1, 3) + K16[2] * powf(L1, 2) + K16[3] * L1 + K16[4];

	Control_Info.R_Leg_Info.LQR_K[1][0] = K21[1] * powf(L1, 3) + K21[2] * powf(L1, 2) + K21[3] * L1 + K21[4];
	Control_Info.R_Leg_Info.LQR_K[1][1] = K22[1] * powf(L1, 3) + K22[2] * powf(L1, 2) + K22[3] * L1 + K22[4];
	Control_Info.R_Leg_Info.LQR_K[1][2] = K23[1] * powf(L1, 3) + K23[2] * powf(L1, 2) + K23[3] * L1 + K23[4];
	Control_Info.R_Leg_Info.LQR_K[1][3] = K24[1] * powf(L1, 3) + K24[2] * powf(L1, 2) + K24[3] * L1 + K24[4];
	Control_Info.R_Leg_Info.LQR_K[1][4] = K25[1] * powf(L1, 3) + K25[2] * powf(L1, 2) + K25[3] * L1 + K25[4];
	Control_Info.R_Leg_Info.LQR_K[1][5] = K26[1] * powf(L1, 3) + K26[2] * powf(L1, 2) + K26[3] * L1 + K26[4];
}

static void Control_Target_Update()
{

	if (Control_Info.Control_Mode == Remote_Control_Mode)
	{

		if (Control_Info.Control_Spin == CHASSMIS_SPIN)
		{

			Control_Info.Target_Velocity = f_Ramp_Calc(Control_Info.Target_Velocity, -remote_ctrl.rc.ch[3] * 0.01f, 0.001f);
			VAL_LIMIT(Control_Info.Target_Velocity, -1.2f, 1.2f);

			Control_Info.Spin.T = (2 * 3.141593f) / INS_Info.Gyro[2]; // 2pi/w
			Control_Info.Spin.cnt++;
			Control_Info.Spin.t = Control_Info.Spin.cnt / 1000.f;
			Control_Info.Spin.Err_t = (1 / INS_Info.Gyro[2]) * Control_Info.Yaw_Err * DegreesToRadians;

			if (Control_Info.Spin.t>(0.f * Control_Info.Spin.T)&&Control_Info.Spin.t < 0.5f * (Control_Info.Spin.T))
			{

				Control_Info.Target_Spin_Velocity = (Control_Info.Target_Velocity * arm_sin_f32(Control_Info.Yaw_Err * DegreesToRadians));

				}else if(Control_Info.Spin.t>(0.5f * Control_Info.Spin.T)&&Control_Info.Spin.t < (Control_Info.Spin.T)){
			
				Control_Info.Target_Spin_Velocity = -Control_Info.Target_Spin_Velocity;
			}
			else
				Control_Info.Target_Spin_Velocity = 0;

			if (Control_Info.Spin.t >= (1.f * Control_Info.Spin.T))
			{

				Control_Info.Spin.t = 0;
				Control_Info.Spin.cnt = 0;
			}

			VAL_LIMIT(Control_Info.Target_Spin_Velocity, -1.2f, 1.2f);
		}
		else
		{

			if ((DJI_Yaw_Motor.Data.Position > 0.f && DJI_Yaw_Motor.Data.Position < PI / 2) || (DJI_Yaw_Motor.Data.Position > -PI / 2 && DJI_Yaw_Motor.Data.Position < 0.f))
			{

					Control_Info.Target_Velocity = f_Ramp_Calc(Control_Info.Target_Velocity, remote_ctrl.rc.ch[3] * 0.01f, 0.0016f);
			   	VAL_LIMIT(Control_Info.Target_Velocity, -1.8f, 1.8f);
			}
			else if ((DJI_Yaw_Motor.Data.Position > PI / 2 && DJI_Yaw_Motor.Data.Position < PI) || (DJI_Yaw_Motor.Data.Position < -PI / 2 && DJI_Yaw_Motor.Data.Position > -PI))
			{

					Control_Info.Target_Velocity = f_Ramp_Calc(Control_Info.Target_Velocity, -remote_ctrl.rc.ch[3] * 0.01f, 0.0016f);
				  VAL_LIMIT(Control_Info.Target_Velocity, -1.8f, 1.8f);
			}
			
		}

		if (remote_ctrl.rc.s[1] == 1)
		{
			 Control_Info.Leg_Length_Mode = CHASSMIS_LEG_LOW;
			// Control_Info.Leg_Length_Mode = CHASSMIS_LEG_HIGH;

			 //Control_Info.Control_Spin = CHASSMIS_SPIN;
			
		}
		else if (remote_ctrl.rc.s[1] == 3)
		{

			// Control_Info.Leg_Length_Mode = CHASSMIS_LEG_Stool;
			Control_Info.Leg_Length_Mode = CHASSMIS_LEG_LOW;
			Control_Info.Control_Spin = CHASSMIS_SPIN_OFF;
		}
	}
	else if (Control_Info.Control_Mode == Key_Board_Mode)
	{

		if (Control_Info.Control_Spin == CHASSMIS_SPIN && Control_Info.Control_Stool_Flag == 0)
		{
						
			Control_Info.Target_Velocity = ((remote_ctrl.key.set.W - remote_ctrl.key.set.S) + (remote_ctrl.key.set.D - remote_ctrl.key.set.A)) * 5.f;

			Control_Info.Spin.T = (2 * 3.141593f) / INS_Info.Gyro[2]; // 2pi/w
			Control_Info.Spin.cnt++;
			Control_Info.Spin.t = Control_Info.Spin.cnt / 1000.f;
			Control_Info.Spin.Err_t = (1 / INS_Info.Gyro[2]) * Control_Info.Yaw_Err * DegreesToRadians;

			if (Control_Info.Spin.t>(0.f * Control_Info.Spin.T)&&Control_Info.Spin.t < 0.5f * (Control_Info.Spin.T))
			{

				if(remote_ctrl.key.set.W == 1 || remote_ctrl.key.set.S == 1){
				
				Control_Info.Target_Spin_Velocity = -(Control_Info.Target_Velocity * arm_sin_f32(Control_Info.Yaw_Err * DegreesToRadians));
					
					
				}else if(remote_ctrl.key.set.A == 1 || remote_ctrl.key.set.D == 1){
				
				Control_Info.Target_Spin_Velocity = -(Control_Info.Target_Velocity * arm_sin_f32((Control_Info.Yaw_Err + 90) * DegreesToRadians));
				
				}
				
				Control_Info.Target_Spin_Velocity = f_Ramp_Calc(Control_Info.Target_Spin_Velocity,Control_Info.Target_Velocity,0.000001f);
				
				 		  VAL_LIMIT(Control_Info.Target_Spin_Velocity,  -Control_Info.Spin.Target_Spin_Velocity_MAX, Control_Info.Spin.Target_Spin_Velocity_MAX);

				}else if(Control_Info.Spin.t>(0.5f * Control_Info.Spin.T)&&Control_Info.Spin.t < (Control_Info.Spin.T)){
			
				Control_Info.Target_Spin_Velocity = Control_Info.Target_Spin_Velocity;
			}
			else
				Control_Info.Target_Spin_Velocity = 0;

			if (Control_Info.Spin.t >= (1.f * Control_Info.Spin.T))
			{

				Control_Info.Spin.t = 0;
				Control_Info.Spin.cnt = 0;
				
			}

			
		}
		
		else if (Control_Info.Jump_Constant_Velocity_Flag == 1)
		{

			if ((DJI_Yaw_Motor.Data.Position > 0.f && DJI_Yaw_Motor.Data.Position < PI / 2) || (DJI_Yaw_Motor.Data.Position > -PI / 2 && DJI_Yaw_Motor.Data.Position < 0.f))
			{

				Control_Info.Target_Velocity = f_Ramp_Calc(Control_Info.Target_Velocity, (remote_ctrl.key.set.W - remote_ctrl.key.set.S) * 5.f, 0.001);
				VAL_LIMIT(Control_Info.Target_Velocity, -1.2f, 1.2f);
			}
			else if ((DJI_Yaw_Motor.Data.Position > PI / 2 && DJI_Yaw_Motor.Data.Position < PI) || (DJI_Yaw_Motor.Data.Position < -PI / 2 && DJI_Yaw_Motor.Data.Position > -PI))
			{

				Control_Info.Target_Velocity = f_Ramp_Calc(Control_Info.Target_Velocity, -(remote_ctrl.key.set.W - remote_ctrl.key.set.S)  * 5.f, 0.001);
				VAL_LIMIT(Control_Info.Target_Velocity, -1.2f, 1.2f);
			}
		}
		else
		{

			if ((DJI_Yaw_Motor.Data.Position > 0.f && DJI_Yaw_Motor.Data.Position < PI / 2) || (DJI_Yaw_Motor.Data.Position > -PI / 2 && DJI_Yaw_Motor.Data.Position < 0.f))
			{

				Control_Info.Target_Velocity = f_Ramp_Calc(Control_Info.Target_Velocity,(remote_ctrl.key.set.W - remote_ctrl.key.set.S)  * 5.f, Control_Info.Growth_Factor);

				VAL_LIMIT(Control_Info.Target_Velocity, -Control_Info.Target_Velocity_MAX, Control_Info.Target_Velocity_MAX);
			}
			else if ((DJI_Yaw_Motor.Data.Position > PI / 2 && DJI_Yaw_Motor.Data.Position < PI) || (DJI_Yaw_Motor.Data.Position < -PI / 2 && DJI_Yaw_Motor.Data.Position > -PI))
			{

				Control_Info.Target_Velocity = f_Ramp_Calc(Control_Info.Target_Velocity, -(remote_ctrl.key.set.W - remote_ctrl.key.set.S)  * 5.f, Control_Info.Growth_Factor);

				VAL_LIMIT(Control_Info.Target_Velocity, -Control_Info.Target_Velocity_MAX, Control_Info.Target_Velocity_MAX);
			}
		}

		
		if(remote_ctrl.key.set.CTRL == 1&& KeyBoard_Info.Flag.CTRL == 0){
	
  	Control_Info.SuperPower_Flag = !Control_Info.SuperPower_Flag;
		
		KeyBoard_Info.Flag.CTRL = 1;
		
	}else if(remote_ctrl.key.set.CTRL == 0){
	
		KeyBoard_Info.Flag.CTRL = 0;
	
	}
	
		
		if(Control_Info.Control_State == CHASSIS_BALANCE){
		
		if (remote_ctrl.key.set.C == 1 && KeyBoard_Info.Flag.C == 0)
		{

			Control_Info.Jump_Constant_Velocity_Flag = !Control_Info.Jump_Constant_Velocity_Flag;

			KeyBoard_Info.Flag.C = 1;
		}
		else if (remote_ctrl.key.set.C  == 0)
		{

			KeyBoard_Info.Flag.C = 0;
			
		}

		if (remote_ctrl.key.set.V == 1 && KeyBoard_Info.Flag.V == 0)
		{

			if (Control_Info.Leg_Length_Mode == CHASSMIS_LEG_LOW)
				Control_Info.Leg_Length_Mode = CHASSMIS_LEG_HIGH;

			else if (Control_Info.Leg_Length_Mode == CHASSMIS_LEG_HIGH)
				Control_Info.Leg_Length_Mode = CHASSMIS_LEG_LOW;

			KeyBoard_Info.Flag.V = 1;
		}
		else if (remote_ctrl.key.set.V == 0)
			KeyBoard_Info.Flag.V = 0;

		
		
		if (remote_ctrl.key.set.F == 1 && KeyBoard_Info.Flag.F == 0)
		{

			Control_Info.Control_Stool_Flag = !Control_Info.Control_Stool_Flag;
			KeyBoard_Info.Flag.F = 1;
			
		}
		else if (remote_ctrl.key.set.F == 0)
		{

			KeyBoard_Info.Flag.F = 0;

		}
		
		if(Control_Info.Control_Stool_Flag ==1) Control_Info.Control_Stool = CHASSMIS_STOOL;
		else if(Control_Info.Control_Stool_Flag ==0) Control_Info.Control_Stool = CHASSMIS_STOOL_OFF;

		if (Control_Info.Control_State == CHASSIS_BALANCE)
		{

			if (remote_ctrl.key.set.SHIFT == 1 &&KeyBoard_Info.Flag.SHIFT == 0)
			{

				Control_Info.Control_Spin_Flag = 1;

				KeyBoard_Info.Flag.SHIFT = 1;
			}
			else if (remote_ctrl.key.set.SHIFT == 0)
			{

				Control_Info.Control_Spin_Flag = 0;
				KeyBoard_Info.Flag.SHIFT = 0;
			}
			
			if (Control_Info.Control_Spin_Flag == 1)
				Control_Info.Control_Spin = CHASSMIS_SPIN;
			else if (Control_Info.Control_Spin_Flag == 0)
				Control_Info.Control_Spin = CHASSMIS_SPIN_OFF;
		}
		else
		{

			Control_Info.Control_Spin_Flag = 0;
			Control_Info.Control_Spin = CHASSMIS_SPIN_OFF;

			remote_ctrl.key.set.SHIFT = 0;
		}
		
	
			if(remote_ctrl.key.set.R == 1&&KeyBoard_Info.Flag.R == 0){
	
	   Control_Info.Jump_Flag = !Control_Info.Jump_Flag;
		
		KeyBoard_Info.Flag.R = 1;
		
	}else if(remote_ctrl.key.set.R == 0){
	
		KeyBoard_Info.Flag.R = 0;
	
	}
		
	
	if(remote_ctrl.key.set.Z == 1&&KeyBoard_Info.Flag.Z == 0){
	
	   Control_Info.Drill_hole_Flag = !Control_Info.Drill_hole_Flag;
		
		KeyBoard_Info.Flag.Z = 1;
		
	}else if(remote_ctrl.key.set.Z == 0){
	
		KeyBoard_Info.Flag.Z = 0;
	
	}
	
	if(remote_ctrl.key.set.E == 1&&KeyBoard_Info.Flag.E == 0){
	
			Control_Info.Control_Stool_Flag = 1;
		  Control_Info.Jump_Constant_Velocity_Flag = 1;
	    KeyBoard_Info.Flag.E = 1;
		
	}else if(remote_ctrl.key.set.E == 0){
	
		 KeyBoard_Info.Flag.E = 0;
	
	}
	
	
	

}else {

  Control_Info.Jump_Constant_Velocity_Flag = 0;
	Control_Info.Leg_Length_Mode = CHASSMIS_LEG_LOW;
	Control_Info.Control_Stool_Flag = 0;
  Control_Info.Control_Spin_Flag = 0;
	Control_Info.Jump_Flag = 0;
	Control_Info.Drill_hole_Flag = 0;
  }	

}
	
			if (Control_Info.Leg_Length_Mode == CHASSMIS_LEG_LOW)
	{

		Control_Info.L_Leg_Info.VMC.Target_L0 = 0.18f;
		Control_Info.R_Leg_Info.VMC.Target_L0 = 0.18f;

		//			Control_Info.L_Leg_Info.VMC.Target_L0 = 0.345f;
		//  		Control_Info.R_Leg_Info.VMC.Target_L0 = 0.355f;
	}
	else if (Control_Info.Leg_Length_Mode == CHASSMIS_LEG_HIGH)
	{

		Control_Info.L_Leg_Info.VMC.Target_L0 = 0.38f;
		Control_Info.R_Leg_Info.VMC.Target_L0 = 0.38f;
	}

		if(Control_Info.Control_State == CHASSMIS_WEAK){
			
			if(Control_Info.Leg_Length_Mode == CHASSMIS_LEG_LOW){
			
		  Control_Info.DM_Possion =f_Ramp_Calc(Control_Info.DM_Possion,0.73,-0.1);
		  VAL_LIMIT(Control_Info.DM_Possion,0 ,0.73);
				
				
			}else if(Control_Info.Leg_Length_Mode == CHASSMIS_LEG_HIGH){
				
				
			Control_Info.DM_Possion =f_Ramp_Calc(Control_Info.DM_Possion,1.75,-0.1);
		  VAL_LIMIT(Control_Info.DM_Possion,0 ,1.75);
		
				
			}
	
	}
	
}

void Control_Measure_Update()
{

	Control_Info.L_Leg_Info.Measure.Phi = -INS_Info.Angle[2];
	Control_Info.L_Leg_Info.Measure.Phi_dot = -INS_Info.Gyro[0];
	Control_Info.L_Leg_Info.Measure.Theta = (1.5707965f - Control_Info.L_Leg_Info.VMC.Phi0) - Control_Info.L_Leg_Info.Measure.Phi;
	Control_Info.L_Leg_Info.Measure.Theta_dot = (Control_Info.L_Leg_Info.Measure.Theta - Control_Info.L_Leg_Info.Measure.Last_Theta) / 0.001f; //+ INS_Info.gyro[2];
	Control_Info.L_Leg_Info.Measure.Last_Theta = Control_Info.L_Leg_Info.Measure.Theta;


	Control_Info.R_Leg_Info.Measure.Phi = -INS_Info.Angle[2];
	Control_Info.R_Leg_Info.Measure.Phi_dot = -INS_Info.Gyro[0];
	Control_Info.R_Leg_Info.Measure.Theta = (Control_Info.R_Leg_Info.VMC.Phi0 - 1.5707965f) - Control_Info.R_Leg_Info.Measure.Phi;
	Control_Info.R_Leg_Info.Measure.Theta_dot = (Control_Info.R_Leg_Info.Measure.Theta - Control_Info.R_Leg_Info.Measure.Last_Theta) / 0.001f; //+ INS_Info.gyro[2];
	Control_Info.R_Leg_Info.Measure.Last_Theta = Control_Info.R_Leg_Info.Measure.Theta;
	
	
	
	if (Control_Info.Control_State == CHASSIS_BALANCE)
	{

		Control_Info.L_Leg_Info.W_wheel = ((Wheel_Hug_Motor[0].Data.Velocity) * (3.141593f / 30.f) / Motor_Reduction_Ratio);

			Control_Info.L_Leg_Info.W_Velocity = ((Control_Info.L_Leg_Info.W_wheel) - Control_Info.L_Leg_Info.VMC.Phi0_dot + INS_Info.Gyro[0]) * Hub_Diameter + (Control_Info.L_Leg_Info.VMC.L0 * Control_Info.L_Leg_Info.Measure.Theta_dot * arm_cos_f32(Control_Info.L_Leg_Info.Measure.Theta));

		Control_Info.L_Leg_Info.Predict_Velocity = Control_Info.L_Leg_Info.Fusion_Velocity + Control_Info.Accel * 0.001f;

		Control_Info.L_Leg_Info.Fusion_Velocity = 0.8f * Control_Info.L_Leg_Info.Predict_Velocity + 0.2f * Control_Info.L_Leg_Info.W_Velocity;

		Control_Info.L_Leg_Info.Measure.Chassis_Velocity = Control_Info.L_Leg_Info.Fusion_Velocity;

		Control_Info.R_Leg_Info.W_wheel = ((-Wheel_Hug_Motor[1].Data.Velocity) * (3.141593f / 30.f) / Motor_Reduction_Ratio);

		Control_Info.R_Leg_Info.W_Velocity = ((Control_Info.R_Leg_Info.W_wheel) - Control_Info.R_Leg_Info.VMC.Phi0_dot + INS_Info.Gyro[0]) * Hub_Diameter  + (Control_Info.R_Leg_Info.VMC.L0 * Control_Info.R_Leg_Info.Measure.Theta_dot * arm_cos_f32(Control_Info.R_Leg_Info.Measure.Theta));

		Control_Info.R_Leg_Info.Predict_Velocity = Control_Info.R_Leg_Info.Fusion_Velocity + Control_Info.Accel * 0.001f;

		Control_Info.R_Leg_Info.Fusion_Velocity = 0.8f * Control_Info.R_Leg_Info.Predict_Velocity + 0.2f * Control_Info.R_Leg_Info.W_Velocity;

		Control_Info.R_Leg_Info.Measure.Chassis_Velocity = Control_Info.R_Leg_Info.Fusion_Velocity;

		Control_Info.Chassis_Velocity = (Control_Info.L_Leg_Info.Measure.Chassis_Velocity + Control_Info.R_Leg_Info.Measure.Chassis_Velocity) / 2.f;

	if (Control_Info.Target_Velocity != 0)
	{

		Control_Info.L_Leg_Info.Measure.Chassis_Position = 0;
		Control_Info.R_Leg_Info.Measure.Chassis_Position = 0;
	}else{

		Control_Info.L_Leg_Info.Measure.Chassis_Position += Control_Info.Chassis_Velocity * 0.001f;

		Control_Info.R_Leg_Info.Measure.Chassis_Position += Control_Info.Chassis_Velocity * 0.001f;
	}

	}else
	 {

		Control_Info.L_Leg_Info.Measure.Chassis_Velocity = 0;
		Control_Info.L_Leg_Info.Measure.Chassis_Position = 0;
		Control_Info.Chassis_Velocity = 0;
		Control_Info.R_Leg_Info.Measure.Chassis_Velocity = 0;
		Control_Info.R_Leg_Info.Measure.Chassis_Position = 0;
 

	}

 Control_Info.Accel =  (float) (( -INS_Info.Accel[1] + powf(INS_Info.Gyro[2],2)*0.155f) - GravityAccel * arm_sin_f32 (-INS_Info.Angle[2])) * arm_cos_f32 (-INS_Info.Angle[2]) + 
	                              (   INS_Info.Accel[2] - GravityAccel* arm_cos_f32 (-INS_Info.Angle[2])) * arm_sin_f32 (-INS_Info.Angle[2]) ; 		
}

void Control_Fly_Calculate()
{

	Control_Info.L_Leg_Info.Measure.F = (((DM_8009_Motor[1].Data.Torque * arm_cos_f32((Control_Info.L_Leg_Info.VMC.Phi0 - Control_Info.L_Leg_Info.VMC.Phi3))) /
										  (0.15f * arm_sin_f32((Control_Info.L_Leg_Info.VMC.Phi3 - (Control_Info.L_Leg_Info.VMC.Phi4))))) -
										 ((DM_8009_Motor[0].Data.Torque * arm_cos_f32((Control_Info.L_Leg_Info.VMC.Phi0 - Control_Info.L_Leg_Info.VMC.Phi2))) /
										  (0.15f * arm_sin_f32((Control_Info.L_Leg_Info.VMC.Phi1 - (Control_Info.L_Leg_Info.VMC.Phi2))))));

	Control_Info.L_Leg_Info.Measure.Tp = Control_Info.L_Leg_Info.VMC.L0 * (((DM_8009_Motor[0].Data.Torque * arm_sin_f32((Control_Info.L_Leg_Info.VMC.Phi0 - Control_Info.L_Leg_Info.VMC.Phi2))) /
																			(0.15f * arm_sin_f32((Control_Info.L_Leg_Info.VMC.Phi1 - (Control_Info.L_Leg_Info.VMC.Phi2))))) -
																		   ((DM_8009_Motor[1].Data.Torque * arm_sin_f32((Control_Info.L_Leg_Info.VMC.Phi0 - Control_Info.L_Leg_Info.VMC.Phi3))) /
																			(0.15f * arm_sin_f32((Control_Info.L_Leg_Info.VMC.Phi3 - (Control_Info.L_Leg_Info.VMC.Phi4))))));

	Control_Info.R_Leg_Info.Measure.F = (((DM_8009_Motor[2].Data.Torque * arm_cos_f32((Control_Info.R_Leg_Info.VMC.Phi0 - Control_Info.R_Leg_Info.VMC.Phi3))) /
										  (0.15f * arm_sin_f32((Control_Info.R_Leg_Info.VMC.Phi3 - (Control_Info.R_Leg_Info.VMC.Phi4))))) -
										 ((DM_8009_Motor[3].Data.Torque * arm_cos_f32((Control_Info.R_Leg_Info.VMC.Phi0 - Control_Info.R_Leg_Info.VMC.Phi2))) /
										  (0.15f * arm_sin_f32((Control_Info.R_Leg_Info.VMC.Phi1 - (Control_Info.R_Leg_Info.VMC.Phi2))))));

	Control_Info.R_Leg_Info.Measure.Tp = Control_Info.R_Leg_Info.VMC.L0 * (((DM_8009_Motor[3].Data.Torque * arm_sin_f32((Control_Info.R_Leg_Info.VMC.Phi0 - Control_Info.R_Leg_Info.VMC.Phi2))) /
																			(0.15f * arm_sin_f32((Control_Info.R_Leg_Info.VMC.Phi1 - (Control_Info.R_Leg_Info.VMC.Phi2))))) -
																		   ((DM_8009_Motor[2].Data.Torque * arm_sin_f32((Control_Info.R_Leg_Info.VMC.Phi0 - Control_Info.R_Leg_Info.VMC.Phi3))) /
																			(0.15f * arm_sin_f32((Control_Info.R_Leg_Info.VMC.Phi3 - (Control_Info.R_Leg_Info.VMC.Phi4))))));
	if (Control_Info.Control_State == CHASSIS_BALANCE)
	{

		Control_Info.L_Leg_Info.Support.P = Control_Info.L_Leg_Info.Measure.F * arm_cos_f32(Control_Info.L_Leg_Info.Measure.Theta) + (-(Control_Info.L_Leg_Info.Measure.Tp * arm_sin_f32(Control_Info.L_Leg_Info.Measure.Theta)) / Control_Info.L_Leg_Info.VMC.L0);

		Control_Info.L_Leg_Info.Support.FN = Control_Info.L_Leg_Info.Support.P + 3.8f * GravityAccel;

		Control_Info.R_Leg_Info.Support.P = Control_Info.R_Leg_Info.Measure.F * arm_cos_f32(Control_Info.R_Leg_Info.Measure.Theta) + ((Control_Info.R_Leg_Info.Measure.Tp * arm_sin_f32(Control_Info.R_Leg_Info.Measure.Theta)) / Control_Info.R_Leg_Info.VMC.L0);

		Control_Info.R_Leg_Info.Support.FN = Control_Info.R_Leg_Info.Support.P + 3.8f * GravityAccel;

		if (Control_Info.L_Leg_Info.Support.FN < 50.f)
			Control_Info.L_Leg_Info.Support.Flag = 1;
		else
			Control_Info.L_Leg_Info.Support.Flag = 0;
		if (Control_Info.R_Leg_Info.Support.FN < 50.f)
			Control_Info.R_Leg_Info.Support.Flag = 1;
		else
			Control_Info.R_Leg_Info.Support.Flag = 0;
	}
	else
	{
		Control_Info.L_Leg_Info.Support.Flag = 0;
		Control_Info.R_Leg_Info.Support.Flag = 0;
		Control_Info.L_Leg_Info.Support.FN = 100.f;
		Control_Info.R_Leg_Info.Support.FN = 100.f;
	}
}



bool Jump , Jump1 , Jump2 ,Jump3,Jump4= 0;
bool Jumping = 0;
static void Control_Jump(){

   if(Control_Info.Jump_Flag == 1 && Jump == 0){ 
	     Jumping = 1;
	     Jump = 1;
	     Jump1 = 0;
		   Jump2 = 0;
		   Jump3 = 0;
		   Jump4 = 0;
	 }else if(Control_Info.Jump_Flag == 0){
	   
		   Jump = 0;
		   Jump1 = 0;
		   Jump2 = 0;
		   Jump3 = 0;
	     Jumping = 0;
		   Jump4 = 0;
	 }
       
if(Jumping == 1){  
	 
	 if(Jump == 1 && Jump1 == 0){
	   
//		   Control_Info.L_Leg_Info.Support.Flag = 0;
//       Control_Info.R_Leg_Info.Support.Flag = 0;
//		   Control_Info.L_Leg_Info.VMC.Target_L0 = 0.11f;
//		   Control_Info.R_Leg_Info.VMC.Target_L0 = 0.11f;
//		 
//	     PID_Leg_length[0].Param.KP = 3000;
//		 	 PID_Leg_length[1].Param.KP = 3000;
//       
//		   PID_Leg_length[0].Param.KD = 0;
//       PID_Leg_length[1].Param.KD = 0;
//		   
//		   PID_Leg_length[0].Param.LimitOutput = 200;
//		   PID_Leg_length[1].Param.LimitOutput = 200;
		 
      Control_Info.Control_Stool_Flag = 0;
		 		Control_Info.L_Leg_Info.Support.Flag = 0;
         Control_Info.R_Leg_Info.Support.Flag = 0; 
		   //if(Jump1==0 && (Control_Info.L_Leg_Info.VMC.L0 - 0.12f) < 0.01f && (Control_Info.R_Leg_Info.VMC.L0 - 0.12f) < 0.01f){
			 
			  Jump1 = 1;
				 
			 
	 
	 }
	 
	 if(Jump1 == 1 && Jump2 == 0){
			   
		 
		     Control_Info.L_Leg_Info.Support.Flag = 0;
         Control_Info.R_Leg_Info.Support.Flag = 0; 
			   Control_Info.L_Leg_Info.VMC.Target_L0 = 0.36f;
		     Control_Info.R_Leg_Info.VMC.Target_L0 = 0.36f;
		 
	       PID_Leg_length[0].Param.KP = 7000;
		 	   PID_Leg_length[1].Param.KP = 7000;
       
		     PID_Leg_length[0].Param.KD = 0;
         PID_Leg_length[1].Param.KD = 0;
		   
		     PID_Leg_length[0].Param.LimitOutput = 500;
		     PID_Leg_length[1].Param.LimitOutput = 500;
			   
				 if(Jump2==0 && (Control_Info.L_Leg_Info.VMC.L0 - 0.33f) > 0.01f && (Control_Info.R_Leg_Info.VMC.L0 - 0.33f) > 0.01f){
			 
			       Jump2 = 1;
				 
			   }
			 
	}
	 
  if(Jump3 == 0 && Jump2 == 1){
	     
		   Control_Info.L_Leg_Info.Support.Flag = 1;
       Control_Info.R_Leg_Info.Support.Flag = 1; 
	     Control_Info.L_Leg_Info.VMC.Target_L0 = 0.14f;
		   Control_Info.R_Leg_Info.VMC.Target_L0 = 0.14f;
//		 	   Control_Info.L_Leg_Info.Target.Theta = -0.3f;
//		   Control_Info.R_Leg_Info.Target.Theta = -0.3f;
	     PID_Leg_length[0].Param.KP = 8000;
		 	 PID_Leg_length[1].Param.KP = 8000;
       
		   PID_Leg_length[0].Param.KD = 0;
       PID_Leg_length[1].Param.KD = 0;
		   
		   PID_Leg_length[0].Param.LimitOutput = 500;
		   PID_Leg_length[1].Param.LimitOutput = 500;
	
	     if(Jump3==0 && (Control_Info.L_Leg_Info.VMC.L0 - 0.16f) < 0.01f && (Control_Info.R_Leg_Info.VMC.L0 - 0.16f) < 0.01f){
			   
			   Jump3 = 1;
			 }
	
	}
	
	
	
	if(Jump4 == 0 && Jump3 == 1){
	     
		   Control_Info.L_Leg_Info.Support.Flag = 1;
       Control_Info.R_Leg_Info.Support.Flag = 1; 
	     Control_Info.L_Leg_Info.VMC.Target_L0 = 0.17f;
		   Control_Info.R_Leg_Info.VMC.Target_L0 = 0.17f;
		 
//		   Control_Info.L_Leg_Info.Target.Theta = -0.3f;
//		   Control_Info.R_Leg_Info.Target.Theta = -0.3f;
		
		
	     PID_Leg_length[0].Param.KP = 5000;
		 	 PID_Leg_length[1].Param.KP = 5000;
       
		   PID_Leg_length[0].Param.KD = 200000;
       PID_Leg_length[1].Param.KD = 200000;
		   
		   PID_Leg_length[0].Param.LimitOutput = 500;
		   PID_Leg_length[1].Param.LimitOutput = 500;
	
	     if(Jump4==0 && fabsf(Control_Info.L_Leg_Info.VMC.L0 - 0.18f) < 0.01f && fabsf(Control_Info.R_Leg_Info.VMC.L0 - 0.18f) < 0.01f){
			   
			   Jump4 = 1;
				 Jumping = 0;
				 Control_Info.Jump_Flag = 0;
				 Control_Info.Control_Stool_Flag = 0;
		     Control_Info.Jump_Constant_Velocity_Flag = 0;

			 }
	   
	}
	  
}
    else{

//       Control_Info.L_Leg_Info.VMC.Target_L0 = 0.17f;
//		   Control_Info.R_Leg_Info.VMC.Target_L0 = 0.17f;
//	     Control_Info.L_Leg_Info.Target.Theta = 0.f;
//		   Control_Info.R_Leg_Info.Target.Theta = 0.f;	 
			
	     PID_Leg_length[0].Param.KP = 1500;
		 	 PID_Leg_length[1].Param.KP = 1500;
       
		   PID_Leg_length[0].Param.KD = 200000;
       PID_Leg_length[1].Param.KD = 200000;
		   
		   PID_Leg_length[0].Param.LimitOutput = 200;
		   PID_Leg_length[1].Param.LimitOutput = 200;


   }	
	Control_Info.L_Leg_Info.Moment.Leg_Length_F = PID_Calculate(&PID_Leg_length[0], Control_Info.L_Leg_Info.VMC.Target_L0, Control_Info.L_Leg_Info.VMC.L0);
	Control_Info.R_Leg_Info.Moment.Leg_Length_F = PID_Calculate(&PID_Leg_length[1], Control_Info.R_Leg_Info.VMC.Target_L0, Control_Info.R_Leg_Info.VMC.L0);
	
}


//static void Climb_10cm(){

// if(Control_Info.Control_State == CHASSIS_BALANCE){
//   
//    if(Control_Info.Control_Mode == Key_Board_Mode){

//			   if(remote_ctrl.key.set.F == 1 && KeyBoard_Info.Flag.F == 0){
//		
//			       Control_Info.Climb.Begin_Climb_Flag = !Control_Info.Climb.Begin_Climb_Flag;
//					   Control_Info.Climb.Climb_Complete_Flag = 0;
//			       KeyBoard_Info.Flag.F = 1;
//		 
//		      }else if(remote_ctrl.key.set.F == 0) KeyBoard_Info.Flag.F = 0;
//			     
//			 
//		
//		}
// 
//		if( Control_Info.Climb.Begin_Climb_Flag == 1 && Control_Info.Climb.Climb_Flag == 0){
//		
//       Control_Info.Leg_Length_Mode = CHASSMIS_LEG_HIGH;
//			
//			if(fabsf(INS_Info.Pitch_Angle) > 10.f) Control_Info.Climb.Climb_Flag = 1;
//		
//		}
//		
//		if(Control_Info.Climb.Climb_Flag == 1 &&  Control_Info.Climb.Climb_Complete_Flag == 0){
//		
//		   if(Control_Info.L_Leg_Info.VMC.L0 <= 0.12f && Control_Info.R_Leg_Info.VMC.L0 <= 0.12f){
//			 
//          Control_Info.Climb.Cnt++;			 	 
//			    if(Control_Info.Climb.Cnt > 300){
//					  Control_Info.Climb.Climb_Complete_Flag = 1;
//						Control_Info.Climb.Cnt = 0;
//					
//					}
//			 }
//		
//		}
//		
//		
//		
//		if( Control_Info.Climb.Climb_Complete_Flag == 1){
//			
//		  Control_Info.Climb.Climb_Flag = 0;
//		  Control_Info.Climb.Climb_Complete_Flag = 0;

//			
//		}
//		
// }

//}	



void Control_LQR_Stand_T_Balance_Tp_Calculate()
{

	if (Control_Info.L_Leg_Info.Support.Flag == 1)
	{

		Control_Info.L_Leg_Info.LQR_K[0][0] = 0;
		Control_Info.L_Leg_Info.LQR_K[0][1] = 0;
		Control_Info.L_Leg_Info.LQR_K[0][2] = 0;
		Control_Info.L_Leg_Info.LQR_K[0][3] = 0;
		Control_Info.L_Leg_Info.LQR_K[0][4] = 0;
		Control_Info.L_Leg_Info.LQR_K[0][5] = 0;

		Control_Info.L_Leg_Info.LQR_K[1][2] = 0;
		Control_Info.L_Leg_Info.LQR_K[1][3] = 0;
		Control_Info.L_Leg_Info.LQR_K[1][4] = 0;
		Control_Info.L_Leg_Info.LQR_K[1][5] = 0;
	}

	if (Control_Info.R_Leg_Info.Support.Flag == 1)
	{

		Control_Info.R_Leg_Info.LQR_K[0][0] = 0;
		Control_Info.R_Leg_Info.LQR_K[0][1] = 0;
		Control_Info.R_Leg_Info.LQR_K[0][2] = 0;
		Control_Info.R_Leg_Info.LQR_K[0][3] = 0;
		Control_Info.R_Leg_Info.LQR_K[0][4] = 0;
		Control_Info.R_Leg_Info.LQR_K[0][5] = 0;

		Control_Info.R_Leg_Info.LQR_K[1][2] = 0;
		Control_Info.R_Leg_Info.LQR_K[1][3] = 0;
		Control_Info.R_Leg_Info.LQR_K[1][4] = 0;
		Control_Info.R_Leg_Info.LQR_K[1][5] = 0;
	}


	Control_Info.L_Leg_Info.LQR_X[0] = (Control_Info.L_Leg_Info.Target.Theta - Control_Info.L_Leg_Info.Measure.Theta);
	Control_Info.L_Leg_Info.LQR_X[1] = (Control_Info.L_Leg_Info.Target.Theta_dot - Control_Info.L_Leg_Info.Measure.Theta_dot);
	Control_Info.L_Leg_Info.LQR_X[2] = (Control_Info.L_Leg_Info.Target.Chassis_Position - Control_Info.L_Leg_Info.Measure.Chassis_Position);

		Control_Info.L_Leg_Info.LQR_X[3] = (Power_Info.VIC_T_Output[0] - Control_Info.Chassis_Velocity);
	
//	Control_Info.L_Leg_Info.LQR_X[3] = (Control_Info.Target_Velocity - Control_Info.Chassis_Velocity);
	
	Control_Info.L_Leg_Info.LQR_X[4] = (Control_Info.L_Leg_Info.Target.Phi - Control_Info.L_Leg_Info.Measure.Phi);
	Control_Info.L_Leg_Info.LQR_X[5] = (Control_Info.L_Leg_Info.Target.Phi_dot - Control_Info.L_Leg_Info.Measure.Phi_dot);

	Control_Info.R_Leg_Info.LQR_X[0] = (Control_Info.R_Leg_Info.Target.Theta - Control_Info.R_Leg_Info.Measure.Theta);
	Control_Info.R_Leg_Info.LQR_X[1] = (Control_Info.R_Leg_Info.Target.Theta_dot - Control_Info.R_Leg_Info.Measure.Theta_dot);
	Control_Info.R_Leg_Info.LQR_X[2] = (Control_Info.R_Leg_Info.Target.Chassis_Position - Control_Info.R_Leg_Info.Measure.Chassis_Position);		
	
	Control_Info.R_Leg_Info.LQR_X[3] = (Power_Info.VIC_T_Output[0] - Control_Info.Chassis_Velocity);
	
	//Control_Info.R_Leg_Info.LQR_X[3] = (Control_Info.Target_Velocity - Control_Info.Chassis_Velocity);
	
	Control_Info.R_Leg_Info.LQR_X[4] = (Control_Info.R_Leg_Info.Target.Phi - Control_Info.R_Leg_Info.Measure.Phi);
	Control_Info.R_Leg_Info.LQR_X[5] = (Control_Info.R_Leg_Info.Target.Phi_dot - Control_Info.R_Leg_Info.Measure.Phi_dot);



	Control_Info.L_Leg_Info.LQR_Output[0][0] = Control_Info.L_Leg_Info.LQR_X[0] * Control_Info.L_Leg_Info.LQR_K[0][0];
	Control_Info.L_Leg_Info.LQR_Output[0][1] = Control_Info.L_Leg_Info.LQR_X[1] * Control_Info.L_Leg_Info.LQR_K[0][1];
	Control_Info.L_Leg_Info.LQR_Output[0][2] = Control_Info.L_Leg_Info.LQR_X[2] * Control_Info.L_Leg_Info.LQR_K[0][2];
	Control_Info.L_Leg_Info.LQR_Output[0][3] = Control_Info.L_Leg_Info.LQR_X[3] * Control_Info.L_Leg_Info.LQR_K[0][3];
	Control_Info.L_Leg_Info.LQR_Output[0][4] = Control_Info.L_Leg_Info.LQR_X[4] * Control_Info.L_Leg_Info.LQR_K[0][4];
	Control_Info.L_Leg_Info.LQR_Output[0][5] = Control_Info.L_Leg_Info.LQR_X[5] * Control_Info.L_Leg_Info.LQR_K[0][5];

	Control_Info.L_Leg_Info.Moment.Stand_T = (Control_Info.L_Leg_Info.LQR_Output[0][0] + Control_Info.L_Leg_Info.LQR_Output[0][1] + Control_Info.L_Leg_Info.LQR_Output[0][2] + Control_Info.L_Leg_Info.LQR_Output[0][3] + Control_Info.L_Leg_Info.LQR_Output[0][4] + Control_Info.L_Leg_Info.LQR_Output[0][5]);


	Control_Info.R_Leg_Info.LQR_Output[0][0] = Control_Info.R_Leg_Info.LQR_X[0] * Control_Info.R_Leg_Info.LQR_K[0][0];
	Control_Info.R_Leg_Info.LQR_Output[0][1] = Control_Info.R_Leg_Info.LQR_X[1] * Control_Info.R_Leg_Info.LQR_K[0][1];
	Control_Info.R_Leg_Info.LQR_Output[0][2] = Control_Info.R_Leg_Info.LQR_X[2] * Control_Info.R_Leg_Info.LQR_K[0][2];
	Control_Info.R_Leg_Info.LQR_Output[0][3] = Control_Info.R_Leg_Info.LQR_X[3] * Control_Info.R_Leg_Info.LQR_K[0][3];
	Control_Info.R_Leg_Info.LQR_Output[0][4] = Control_Info.R_Leg_Info.LQR_X[4] * Control_Info.R_Leg_Info.LQR_K[0][4];
	Control_Info.R_Leg_Info.LQR_Output[0][5] = Control_Info.R_Leg_Info.LQR_X[5] * Control_Info.R_Leg_Info.LQR_K[0][5];

	Control_Info.R_Leg_Info.Moment.Stand_T = (Control_Info.R_Leg_Info.LQR_Output[0][0] + Control_Info.R_Leg_Info.LQR_Output[0][1] + Control_Info.R_Leg_Info.LQR_Output[0][2] + Control_Info.R_Leg_Info.LQR_Output[0][3] + Control_Info.R_Leg_Info.LQR_Output[0][4] + Control_Info.R_Leg_Info.LQR_Output[0][5]);


	Control_Info.L_Leg_Info.LQR_Output[1][0] = Control_Info.L_Leg_Info.LQR_X[0] * Control_Info.L_Leg_Info.LQR_K[1][0];
	Control_Info.L_Leg_Info.LQR_Output[1][1] = Control_Info.L_Leg_Info.LQR_X[1] * Control_Info.L_Leg_Info.LQR_K[1][1];
	Control_Info.L_Leg_Info.LQR_Output[1][2] = Control_Info.L_Leg_Info.LQR_X[2] * Control_Info.L_Leg_Info.LQR_K[1][2];
	Control_Info.L_Leg_Info.LQR_Output[1][3] = Control_Info.L_Leg_Info.LQR_X[3] * Control_Info.L_Leg_Info.LQR_K[1][3];
	Control_Info.L_Leg_Info.LQR_Output[1][4] = Control_Info.L_Leg_Info.LQR_X[4] * Control_Info.L_Leg_Info.LQR_K[1][4];
	Control_Info.L_Leg_Info.LQR_Output[1][5] = Control_Info.L_Leg_Info.LQR_X[5] * Control_Info.L_Leg_Info.LQR_K[1][5];

	Control_Info.L_Leg_Info.Moment.Balance_Tp = Control_Info.L_Leg_Info.LQR_Output[1][0] + Control_Info.L_Leg_Info.LQR_Output[1][1] + Control_Info.L_Leg_Info.LQR_Output[1][2] + Control_Info.L_Leg_Info.LQR_Output[1][3] + Control_Info.L_Leg_Info.LQR_Output[1][4] + Control_Info.L_Leg_Info.LQR_Output[1][5];

	Control_Info.L_Leg_Info.Moment.Balance_Tp = -Control_Info.L_Leg_Info.Moment.Balance_Tp;


	Control_Info.R_Leg_Info.LQR_Output[1][0] = Control_Info.R_Leg_Info.LQR_X[0] * Control_Info.R_Leg_Info.LQR_K[1][0];
	Control_Info.R_Leg_Info.LQR_Output[1][1] = Control_Info.R_Leg_Info.LQR_X[1] * Control_Info.R_Leg_Info.LQR_K[1][1];
	Control_Info.R_Leg_Info.LQR_Output[1][2] = Control_Info.R_Leg_Info.LQR_X[2] * Control_Info.R_Leg_Info.LQR_K[1][2];
	Control_Info.R_Leg_Info.LQR_Output[1][3] = Control_Info.R_Leg_Info.LQR_X[3] * Control_Info.R_Leg_Info.LQR_K[1][3];
	Control_Info.R_Leg_Info.LQR_Output[1][4] = Control_Info.R_Leg_Info.LQR_X[4] * Control_Info.R_Leg_Info.LQR_K[1][4];
	Control_Info.R_Leg_Info.LQR_Output[1][5] = Control_Info.R_Leg_Info.LQR_X[5] * Control_Info.R_Leg_Info.LQR_K[1][5];

	Control_Info.R_Leg_Info.Moment.Balance_Tp = Control_Info.R_Leg_Info.LQR_Output[1][0] + Control_Info.R_Leg_Info.LQR_Output[1][1] + Control_Info.R_Leg_Info.LQR_Output[1][2] + Control_Info.R_Leg_Info.LQR_Output[1][3] + Control_Info.R_Leg_Info.LQR_Output[1][4] + Control_Info.R_Leg_Info.LQR_Output[1][5];

	Control_Info.R_Leg_Info.Moment.Balance_Tp = Control_Info.R_Leg_Info.Moment.Balance_Tp;

}

static void Control_YAW_Turn_Calculate()
{
	if (Control_Info.Leg_Length_Mode == CHASSMIS_LEG_LOW)
	{

		Control_Info.L_Leg_Info.Gravity_Compensation = 130.f;
		Control_Info.R_Leg_Info.Gravity_Compensation = 130.f;
	}
	else if (Control_Info.Leg_Length_Mode == CHASSMIS_LEG_HIGH)
	{

		Control_Info.L_Leg_Info.Gravity_Compensation = 145.f;
		Control_Info.R_Leg_Info.Gravity_Compensation = 145.f;
	}

	Control_Info.Yaw_Err = -DJI_Yaw_Motor.Data.Position * RadiansToDegrees;

	// Control_Info.Yaw_Err = remote_ctrl.rc.ch[0]*0.11f;

//	if (Control_Info.Yaw_Err >= 90.f)
//		Control_Info.Yaw_Err -= 180.f;
//	if (Control_Info.Yaw_Err <= -90.f)
//		Control_Info.Yaw_Err += 180.f;
	
	
	if (Control_Info.Control_Spin == CHASSMIS_SPIN)
	{

		if (Control_Info.Yaw_Err >= 180.f)
		Control_Info.Yaw_Err -= 360.f;
	if (Control_Info.Yaw_Err <= -180.f)
		Control_Info.Yaw_Err += 360.f;
		
	}else if (Control_Info.Control_Spin == CHASSMIS_SPIN_OFF)
	{

	if (Control_Info.Yaw_Err >= 90.f)
		Control_Info.Yaw_Err -= 180.f;
	if (Control_Info.Yaw_Err <= -90.f)
		Control_Info.Yaw_Err += 180.f;
		
	}

	PID_Calculate(&PID_Yaw[0], 0, Control_Info.Yaw_Err);
	PID_Calculate(&PID_Yaw[1], PID_Yaw[0].Output, INS_Info.Yaw_Gyro);

	//	Control_Info.L_Leg_Info.Moment.Turn_T = PID_Yaw[1].Output;
	//	Control_Info.R_Leg_Info.Moment.Turn_T = -PID_Yaw[1].Output;

	if (Control_Info.Control_Spin == CHASSMIS_SPIN)
	{

		Control_Info.Spin.Target_Speed = Control_Info.Spin.Target_Speed ;
		Control_Info.L_Leg_Info.Moment.Spin_T = PID_Calculate(&PID_Spin, Control_Info.Spin.Target_Speed, INS_Info.Yaw_Gyro);
		Control_Info.R_Leg_Info.Moment.Spin_T = -Control_Info.L_Leg_Info.Moment.Spin_T;
		Control_Info.L_Leg_Info.Moment.T = (Control_Info.L_Leg_Info.Moment.Stand_T * Control_Info.K_Stand) + (Control_Info.L_Leg_Info.Moment.Spin_T);
		Control_Info.R_Leg_Info.Moment.T = -((Control_Info.R_Leg_Info.Moment.Stand_T * Control_Info.K_Stand) + (Control_Info.R_Leg_Info.Moment.Spin_T));
		
//	  Control_Info.L_Leg_Info.Moment.T = (Control_Info.L_Leg_Info.Moment.Stand_T * Control_Info.K_Stand) ;
//		Control_Info.R_Leg_Info.Moment.T = -((Control_Info.R_Leg_Info.Moment.Stand_T * Control_Info.K_Stand));
		
	}
	else if (Control_Info.Control_Spin == CHASSMIS_SPIN_OFF)
	{

		Control_Info.L_Leg_Info.Moment.Turn_T = PID_Yaw[1].Output;
		Control_Info.R_Leg_Info.Moment.Turn_T = -PID_Yaw[1].Output;
		Control_Info.L_Leg_Info.Moment.T = (Control_Info.L_Leg_Info.Moment.Stand_T * Control_Info.K_Stand) + (Power_Info.Turn_T_Output[0] * Control_Info.K_Turn);
		Control_Info.R_Leg_Info.Moment.T = -((Control_Info.R_Leg_Info.Moment.Stand_T * Control_Info.K_Stand) + (Power_Info.Turn_T_Output[1] * Control_Info.K_Turn));
	}


	// ����
	//	Control_Info.L_Leg_Info.Moment.T = (Control_Info.L_Leg_Info.Moment.Stand_T * Control_Info.K_Stand)+ (Power_Info.Turn_T_Output[0] * Control_Info.K_Turn);
	//	Control_Info.R_Leg_Info.Moment.T = -((Control_Info.R_Leg_Info.Moment.Stand_T * Control_Info.K_Stand)+( Power_Info.Turn_T_Output[1] * Control_Info.K_Turn));

	VAL_LIMIT(Control_Info.L_Leg_Info.Moment.T, -14000.f, 14000.f);
	VAL_LIMIT(Control_Info.R_Leg_Info.Moment.T, -14000.f, 14000.f);


	Control_Info.L_Leg_Info.Moment.Roll_F = -INS_Info.Roll_Angle * 28.f;
	Control_Info.R_Leg_Info.Moment.Roll_F =  INS_Info.Roll_Angle * 28.f;


	PID_Calculate(&PID_Leg_Coordinate, 0, Control_Info.L_Leg_Info.Measure.Theta - Control_Info.R_Leg_Info.Measure.Theta);

	Control_Info.L_Leg_Info.Moment.Leg_Coordinate_Tp = -PID_Leg_Coordinate.Output;
	Control_Info.R_Leg_Info.Moment.Leg_Coordinate_Tp = -PID_Leg_Coordinate.Output;

	if (Control_Info.L_Leg_Info.Support.Flag == 1)
	{
		Control_Info.L_Leg_Info.Moment.Stand_T = 0;
		Control_Info.L_Leg_Info.Moment.Turn_T = 0;
		Control_Info.L_Leg_Info.Moment.T = 0;
		Control_Info.L_Leg_Info.Gravity_Compensation = 200.f;
		Control_Info.L_Leg_Info.Moment.Roll_F = 0;
	}

	if (Control_Info.R_Leg_Info.Support.Flag == 1)
	{
		Control_Info.R_Leg_Info.Moment.Stand_T = 0;
		Control_Info.R_Leg_Info.Moment.Turn_T = 0;
		Control_Info.R_Leg_Info.Moment.T = 0;
		Control_Info.R_Leg_Info.Gravity_Compensation = 200.f;
		Control_Info.R_Leg_Info.Moment.Roll_F = 0;
	}

	Control_Info.L_Leg_Info.Moment.F = Control_Info.L_Leg_Info.Gravity_Compensation + Control_Info.L_Leg_Info.Moment.Leg_Length_F + Control_Info.L_Leg_Info.Moment.Roll_F;
	Control_Info.R_Leg_Info.Moment.F = Control_Info.R_Leg_Info.Gravity_Compensation + Control_Info.R_Leg_Info.Moment.Leg_Length_F + Control_Info.R_Leg_Info.Moment.Roll_F;

	Control_Info.L_Leg_Info.Moment.Tp = Control_Info.L_Leg_Info.Moment.Balance_Tp + Control_Info.L_Leg_Info.Moment.Leg_Coordinate_Tp;
	Control_Info.R_Leg_Info.Moment.Tp = Control_Info.R_Leg_Info.Moment.Balance_Tp + Control_Info.R_Leg_Info.Moment.Leg_Coordinate_Tp;


}

void VMC_F_Tp_To_Joint_Calculate()
{

	Control_Info.L_Leg_Info.Phi0_3 = Control_Info.L_Leg_Info.VMC.Phi0 - Control_Info.L_Leg_Info.VMC.Phi3;
	Control_Info.L_Leg_Info.Phi1_2 = Control_Info.L_Leg_Info.VMC.Phi1 - Control_Info.L_Leg_Info.VMC.Phi2;
	Control_Info.L_Leg_Info.Phi3_2 = Control_Info.L_Leg_Info.VMC.Phi3 - Control_Info.L_Leg_Info.VMC.Phi2;
	Control_Info.L_Leg_Info.Phi0_2 = Control_Info.L_Leg_Info.VMC.Phi0 - Control_Info.L_Leg_Info.VMC.Phi2;
	Control_Info.L_Leg_Info.Phi3_4 = Control_Info.L_Leg_Info.VMC.Phi3 - Control_Info.L_Leg_Info.VMC.Phi4;

	Control_Info.L_Leg_Info.SendValue.T1 = (Control_Info.L_Leg_Info.VMC.L1 * arm_sin_f32(Control_Info.L_Leg_Info.Phi1_2) *
											(Control_Info.L_Leg_Info.Moment.F * Control_Info.L_Leg_Info.VMC.L0 * arm_sin_f32(Control_Info.L_Leg_Info.Phi0_3) + Control_Info.L_Leg_Info.Moment.Tp * arm_cos_f32(Control_Info.L_Leg_Info.Phi0_3)) / Control_Info.L_Leg_Info.VMC.L0 * arm_sin_f32(Control_Info.L_Leg_Info.Phi3_2));

	Control_Info.L_Leg_Info.SendValue.T2 = (Control_Info.L_Leg_Info.VMC.L4 * arm_sin_f32(Control_Info.L_Leg_Info.Phi3_4) *
											(Control_Info.L_Leg_Info.Moment.F * Control_Info.L_Leg_Info.VMC.L0 * arm_sin_f32(Control_Info.L_Leg_Info.Phi0_2) + Control_Info.L_Leg_Info.Moment.Tp * arm_cos_f32(Control_Info.L_Leg_Info.Phi0_2)) / Control_Info.L_Leg_Info.VMC.L0 * arm_sin_f32(Control_Info.L_Leg_Info.Phi3_2));

	Control_Info.R_Leg_Info.Phi0_3 = Control_Info.R_Leg_Info.VMC.Phi0 - Control_Info.R_Leg_Info.VMC.Phi3;
	Control_Info.R_Leg_Info.Phi1_2 = Control_Info.R_Leg_Info.VMC.Phi1 - Control_Info.R_Leg_Info.VMC.Phi2;
	Control_Info.R_Leg_Info.Phi3_2 = Control_Info.R_Leg_Info.VMC.Phi3 - Control_Info.R_Leg_Info.VMC.Phi2;
	Control_Info.R_Leg_Info.Phi0_2 = Control_Info.R_Leg_Info.VMC.Phi0 - Control_Info.R_Leg_Info.VMC.Phi2;
	Control_Info.R_Leg_Info.Phi3_4 = Control_Info.R_Leg_Info.VMC.Phi3 - Control_Info.R_Leg_Info.VMC.Phi4;

	Control_Info.R_Leg_Info.SendValue.T1 = (Control_Info.R_Leg_Info.VMC.L1 * arm_sin_f32(Control_Info.R_Leg_Info.Phi1_2) *
											(Control_Info.R_Leg_Info.Moment.F * Control_Info.R_Leg_Info.VMC.L0 * arm_sin_f32(Control_Info.R_Leg_Info.Phi0_3) + Control_Info.R_Leg_Info.Moment.Tp * arm_cos_f32(Control_Info.R_Leg_Info.Phi0_3)) / Control_Info.R_Leg_Info.VMC.L0 * arm_sin_f32(Control_Info.R_Leg_Info.Phi3_2));

	Control_Info.R_Leg_Info.SendValue.T2 = (Control_Info.R_Leg_Info.VMC.L4 * arm_sin_f32(Control_Info.R_Leg_Info.Phi3_4) *
											(Control_Info.R_Leg_Info.Moment.F * Control_Info.R_Leg_Info.VMC.L0 * arm_sin_f32(Control_Info.R_Leg_Info.Phi0_2) + Control_Info.R_Leg_Info.Moment.Tp * arm_cos_f32(Control_Info.R_Leg_Info.Phi0_2)) / Control_Info.R_Leg_Info.VMC.L0 * arm_sin_f32(Control_Info.R_Leg_Info.Phi3_2));

	VAL_LIMIT(Control_Info.L_Leg_Info.SendValue.T1, -54.f, 54.f);
	VAL_LIMIT(Control_Info.L_Leg_Info.SendValue.T2, -54.f, 54.f);
	VAL_LIMIT(Control_Info.R_Leg_Info.SendValue.T1, -54.f, 54.f);
	VAL_LIMIT(Control_Info.R_Leg_Info.SendValue.T2, -54.f, 54.f);
}

void Control_Stool()
{

	if (Control_Info.Control_Stool_Flag == 1)
	{


		Control_Info.DM_Possion =f_Ramp_Calc(Control_Info.DM_Possion,0.73,-0.1f);
		VAL_LIMIT(Control_Info.DM_Possion,0 ,0.73);
		
		if (Control_Info.Control_Spin == CHASSMIS_SPIN)
		{
		Control_Info.Small_Stool.Target_V =  (remote_ctrl.key.set.W - remote_ctrl.key.set.S)  * Control_Info.Small_Stool.Target_Spin_Velocity_MAX;

			Control_Info.Spin.T = (2 * 3.141593f) / INS_Info.Gyro[2]; // 2pi/w
			Control_Info.Spin.cnt++;
			Control_Info.Spin.t = Control_Info.Spin.cnt / 1000.f;
			Control_Info.Spin.Err_t = (1 / INS_Info.Gyro[2]) * Control_Info.Yaw_Err * DegreesToRadians;

			if (Control_Info.Spin.t>(0.f * Control_Info.Spin.T)&&Control_Info.Spin.t < 0.5f * (Control_Info.Spin.T))
			{

					Control_Info.Small_Stool.Spin_Target_V = (Control_Info.Small_Stool.Target_V * arm_sin_f32(Control_Info.Yaw_Err * DegreesToRadians));
				
				Control_Info.Small_Stool.Spin_Target_V = f_Ramp_Calc(Control_Info.Small_Stool.Spin_Target_V,Control_Info.Small_Stool.Target_V,30);
				
				 		  VAL_LIMIT(Control_Info.Small_Stool.Spin_Target_V,  -Control_Info.Small_Stool.Target_Spin_Velocity_MAX, Control_Info.Small_Stool.Target_Spin_Velocity_MAX);

				}else if(Control_Info.Spin.t>(0.5f * Control_Info.Spin.T)&&Control_Info.Spin.t < (Control_Info.Spin.T)){
			
				Control_Info.Small_Stool.Spin_Target_V = -Control_Info.Small_Stool.Spin_Target_V;
			}
			else
				Control_Info.Small_Stool.Spin_Target_V = 0;

			if (Control_Info.Spin.t >= (1.f * Control_Info.Spin.T))
			{

				Control_Info.Spin.t = 0;
				Control_Info.Spin.cnt = 0;
			}
			
			
		

			Control_Info.Small_Stool.Spin_Speed = Control_Info.Small_Stool.Spin_Speed;

			Control_Info.L_Leg_Info.Moment.Spin_T = PID_Calculate(&PID_Stool_Spin, Control_Info.Small_Stool.Spin_Speed, INS_Info.Yaw_Gyro);
			Control_Info.R_Leg_Info.Moment.Spin_T = Control_Info.L_Leg_Info.Moment.Spin_T;

			PID_Calculate(&PID_Stool[0], -Control_Info.Small_Stool.Spin_Target_V, Wheel_Hug_Motor[0].Data.Velocity);
			PID_Calculate(&PID_Stool[1], Control_Info.Small_Stool.Spin_Target_V, Wheel_Hug_Motor[1].Data.Velocity);

			Control_Info.Small_Stool.Output[0] = PID_Stool[0].Output + Control_Info.L_Leg_Info.Moment.Spin_T;
			Control_Info.Small_Stool.Output[1] = PID_Stool[1].Output + Control_Info.R_Leg_Info.Moment.Spin_T;
		}
		else if (Control_Info.Control_Spin == CHASSMIS_SPIN_OFF)
		{

		if ((DJI_Yaw_Motor.Data.Position > 0.f && DJI_Yaw_Motor.Data.Position < PI / 2) || (DJI_Yaw_Motor.Data.Position > -PI / 2 && DJI_Yaw_Motor.Data.Position < 0.f))
			{

        Control_Info.Small_Stool.Target_V = -(remote_ctrl.key.set.W - remote_ctrl.key.set.S)  * Control_Info.Target_Stool_Velocity_MAX * Power_Info.Plimit;
			
				if(Control_Info.Jump_Constant_Velocity_Flag == 1)
					
	        Control_Info.Small_Stool.Target_V = -(remote_ctrl.key.set.W - remote_ctrl.key.set.S)  * 5000 * Power_Info.Plimit;

				
			}
			else if ((DJI_Yaw_Motor.Data.Position > PI / 2 && DJI_Yaw_Motor.Data.Position < PI) || (DJI_Yaw_Motor.Data.Position < -PI / 2 && DJI_Yaw_Motor.Data.Position > -PI))
			{

       Control_Info.Small_Stool.Target_V = (remote_ctrl.key.set.W - remote_ctrl.key.set.S)  * Control_Info.Target_Stool_Velocity_MAX * Power_Info.Plimit;
				
				if(Control_Info.Jump_Constant_Velocity_Flag == 1)
					
	        Control_Info.Small_Stool.Target_V =(remote_ctrl.key.set.W - remote_ctrl.key.set.S)  * 5000 * Power_Info.Plimit;
				
			}
			
			
			if(fabs(INS_Info.Pitch_Angle)>7.f){
			
				Control_Info.Slope.cos = arm_cos_f32(INS_Info.Pitch_Angle * DegreesToRadians);
			  Control_Info.Slope.sin = arm_sin_f32(INS_Info.Pitch_Angle * DegreesToRadians);
				
			}else{
				
        Control_Info.Slope.cos = 1;
        Control_Info.Slope.sin = 0;
				
       }
			
		Control_Info.Slope.K = (Control_Info.Slope.cos + Control_Info.Slope.sin);

			Control_Info.Yaw_Err = -DJI_Yaw_Motor.Data.Position * RadiansToDegrees;

			// Control_Info.Yaw_Err = remote_ctrl.rc.ch[0]*0.25f;

			if (Control_Info.Yaw_Err >= 90.f)
				Control_Info.Yaw_Err -= 180.f;
			if (Control_Info.Yaw_Err <= -90.f)
				Control_Info.Yaw_Err += 180.f;

			PID_Calculate(&PID_Yaw_Stool[0], 0, Control_Info.Yaw_Err);
			PID_Calculate(&PID_Yaw_Stool[1], PID_Yaw_Stool[0].Output, INS_Info.Yaw_Gyro);

			PID_Calculate(&PID_Stool[0], -Control_Info.Small_Stool.Target_V, Wheel_Hug_Motor[0].Data.Velocity);
			PID_Calculate(&PID_Stool[1], Control_Info.Small_Stool.Target_V, Wheel_Hug_Motor[1].Data.Velocity);

			Control_Info.Small_Stool.Output[0] = PID_Stool[0].Output + PID_Yaw_Stool[1].Output;
			Control_Info.Small_Stool.Output[1] = PID_Stool[1].Output + PID_Yaw_Stool[1].Output;
		}

		if (Control_Info.Control_Stool_Flag == 1)
		{

			Control_Info.Small_Stool.Output[0] = Control_Info.Small_Stool.Output[0] * Control_Info.Slope.K;
			Control_Info.Small_Stool.Output[1] = Control_Info.Small_Stool.Output[1] * Control_Info.Slope.K;
		}
		else if (Control_Info.Control_Stool_Flag == 0)
		{

			Control_Info.Small_Stool.Output[0] = 0;
			Control_Info.Small_Stool.Output[1] = 0;
		}
	}
}

void Control_Toggle()
{

			if(Control_Info.Tigger.Vision_IF_Fire== 1){
			
			Control_Info.Tigger.Vision_IF_Fire_Enable = 1;
			
			}else if(Control_Info.Tigger.Vision_IF_Fire== 0){
				
				if(Control_Info.Tigger.Vision_IF_Fire_Enable == 0) {
					
					Control_Info.Tigger.Vision_IF_Fire_Enable = 0;
					
				}else Control_Info.Tigger.Vision_IF_Fire_Enable--;
			
			}
			
			VAL_LIMIT(Control_Info.Tigger.Vision_IF_Fire_Enable,0,1);
	
	
	if (Control_Info.Control_Mode == Remote_Control_Mode)
	{

	 if(remote_ctrl.rc.s[0] != 2){

			if (remote_ctrl.rc.ch[4] < -650)
			{

				if(Control_Info.Gimbal_Mode == 1){
				
				if(Control_Info.Tigger.Vision_IF_Fire> 0){
					
				
				Control_Info.Tigger.Tigger_Speed = remote_ctrl.rc.ch[4] * 4.f;
				VAL_LIMIT(Control_Info.Tigger.Tigger_Speed, -5000, 0);
				Control_Info.Tigger_Output[0] = PID_Calculate(&PID_Trigger, Control_Info.Tigger.Tigger_Speed, Toggle_Motor.Data.Velocity);
				Control_Info.Tigger_Output[0] = Control_Info.Tigger_Output[0];
					
				}else{
				
				Control_Info.Tigger.Tigger_Speed = 0;
				Control_Info.Tigger_Output[0] = 0;
				
				}
			}else{
			
				Control_Info.Tigger.Tigger_Speed = remote_ctrl.rc.ch[4] * 6.f;
				VAL_LIMIT(Control_Info.Tigger.Tigger_Speed, -5000, 0);
				Control_Info.Tigger_Output[0] = PID_Calculate(&PID_Trigger, Control_Info.Tigger.Tigger_Speed, Toggle_Motor.Data.Velocity);
				Control_Info.Tigger_Output[0] = Control_Info.Tigger_Output[0];
			
			
			}
		}
			else
			{

				Control_Info.Tigger.Tigger_Speed = 0;
				Control_Info.Tigger_Output[0] = 0;
			}
		}
	}
	else if (Control_Info.Control_Mode == Key_Board_Mode)
	{

		if(Control_Info.Single_Flag == 1){
			
			if(Control_Info.Shoot_Flag == 1){
		
				if(remote_ctrl.mouse.press_l == 1 &&Single_Flag == 0){
				
			Control_Info.Tigger.Angle -= (float)(360/8.f);
					
		//	Control_Info.Tigger.Angle = Toggle_Motor.Data.Angle - 45.f;
					
			Single_Flag = 1;
					
		}else if(remote_ctrl.mouse.press_l == 0)		
		{
			Single_Flag = 0;
		}
		
			PID_Calculate(&PID_Fire_Single[0],Control_Info.Tigger.Angle,Toggle_Motor.Data.Angle);
		  PID_Calculate(&PID_Fire_Single[1],PID_Fire_Single[0].Output,Toggle_Motor.Data.Velocity);
			Control_Info.Tigger_Output[0] = PID_Fire_Single[1].Output;
		
		
			}
			
	if ((Toggle_Motor.Data.Current <  -9000) && !Control_Info.Tigger.Lock_Flag)
	  { 

		Control_Info.Tigger.Cnt1++;

		if (Control_Info.Tigger.Cnt1 > 300)
		{

			Control_Info.Tigger.Lock_Flag = 1;
			Control_Info.Tigger.Cnt1 = 0;
		}
	}

	if (Control_Info.Tigger.Lock_Flag == 1)
	{

   Control_Info.Tigger.Tigger_Speed = 4000;

		Control_Info.Tigger.Cnt2++;

		if (Control_Info.Tigger.Cnt2 > 400 || (Toggle_Motor.Data.Current > 9000))
		{

			Control_Info.Tigger.Cnt2 = 0;
			Control_Info.Tigger.Lock_Flag = 0;
		}
		
	Control_Info.Tigger_Output[0] = PID_Calculate(&PID_Trigger, Control_Info.Tigger.Tigger_Speed, Toggle_Motor.Data.Velocity);
	Control_Info.Tigger_Output[0] = Control_Info.Tigger_Output[0];
		
	}
			
		}else{
			
		Control_Info.Tigger.Heat.Heat_Ctrl_Err = Referee_System_Info.robot_status.shooter_barrel_heat_limit - Referee_System_Info.power_heat_data.shooter_17mm_1_barrel_heat;

		if (Control_Info.Tigger.Heat.Shoot_Count == 0)
		{

			Control_Info.Tigger.Heat.Shoot_Time = (Control_Info.Tigger.Heat.Heat_Ctrl_Err + 2 * Referee_System_Info.robot_status.shooter_barrel_cooling_value) * 10;
			VAL_LIMIT(Control_Info.Tigger.Heat.Shoot_Time, 200, 5600);

			if (Control_Info.Tigger.Heat.Heat_Ctrl_Err < 100)
			{

				Control_Info.Tigger.Heat.Tigger_Speed = (10 * Control_Info.Tigger.Heat.Heat_Ctrl_Err - Referee_System_Info.robot_status.shooter_barrel_cooling_value - 3 * BulletHeat17) / (BulletHeat17 * (Control_Info.Tigger.Heat.Shoot_Time / 100.f)) + Referee_System_Info.robot_status.shooter_barrel_cooling_value / BulletHeat17;
			}
			else
			{

				Control_Info.Tigger.Heat.Tigger_Speed = (10 * Control_Info.Tigger.Heat.Heat_Ctrl_Err - Referee_System_Info.robot_status.shooter_barrel_cooling_value - 5 * BulletHeat17) / (BulletHeat17 * (Control_Info.Tigger.Heat.Shoot_Time / 100.f)) + Referee_System_Info.robot_status.shooter_barrel_cooling_value / BulletHeat17;
			}
		}
		else if (0 < Control_Info.Tigger.Heat.Shoot_Count && Control_Info.Tigger.Heat.Shoot_Count < Control_Info.Tigger.Heat.Shoot_Time)
		{

	//		Control_Info.Tigger.Heat.BulletFeed = (Control_Info.Tigger.Heat.Tigger_Speed * 2 * PI / 8);
			
				Control_Info.Tigger.Heat.BulletFeed = (Control_Info.Tigger.Heat.Tigger_Speed);

				VAL_LIMIT(Control_Info.Tigger.Heat.BulletFeed, 0.0f, 24.0f);
		}
		else
		{
			Control_Info.Tigger.Heat.BulletFeed = ((Referee_System_Info.robot_status.shooter_barrel_cooling_value / BulletHeat17) );
			
			VAL_LIMIT(Control_Info.Tigger.Heat.BulletFeed, 0.0f, 24.0f);
		}

		if (Control_Info.Tigger.Heat.Shoot_Count < Control_Info.Tigger.Heat.Shoot_Time)
		{
			Control_Info.Tigger.Heat.Shoot_Count++;
		}
		Control_Info.Tigger.Heat.Last_Shoot_time = Control_Info.Tigger.Heat.Shoot_Time;

		if (Control_Info.Tigger.Heat.Heat_Ctrl_Err >= 50)
		{
			if (Control_Info.Tigger.Heat.Shoot_Count >= Control_Info.Tigger.Heat.Shoot_Time)
			{
				Control_Info.Tigger.Heat.Shoot_Count = 0;
			}
		}
		else if (Control_Info.Tigger.Heat.Heat_Ctrl_Err <= 20)
		{
			Control_Info.Tigger.Heat.Shoot_Count = Control_Info.Tigger.Heat.Last_Shoot_time;
		}
		else if (Control_Info.Tigger.Heat.Heat_Ctrl_Err <= 0)
		{

			Control_Info.Tigger.Heat.BulletFeed = 0;
		}

		if (remote_ctrl.mouse.press_l == 1)
		{
			if(Control_Info.Gimbal_Mode == 1){
			
				if(Control_Info.Tigger.Vision_IF_Fire > 0){ 
					
		Control_Info.Tigger.Tigger_Speed = Control_Info.Tigger.Heat.BulletFeed * -290.f;
				
				}else 	Control_Info.Tigger.Tigger_Speed  = 0;
				
			}else Control_Info.Tigger.Tigger_Speed = Control_Info.Tigger.Heat.BulletFeed * -290.f;
			
		}
		else
		{

			Control_Info.Tigger.Tigger_Speed = 0;
		}
		
		if ((Toggle_Motor.Data.Current < -9000) && !Control_Info.Tigger.Lock_Flag)
	{ 

		Control_Info.Tigger.Cnt1++;

		if (Control_Info.Tigger.Cnt1 > 300)
		{

			Control_Info.Tigger.Lock_Flag = 1;
			Control_Info.Tigger.Cnt1 = 0;
		}
	}

	if (Control_Info.Tigger.Lock_Flag == 1)
	{

		Control_Info.Tigger.Tigger_Speed = 8000;

		Control_Info.Tigger.Cnt2++;

		if (Control_Info.Tigger.Cnt2 > 400 || (Toggle_Motor.Data.Current > 9000))
		{

			Control_Info.Tigger.Cnt2 = 0;
			Control_Info.Tigger.Lock_Flag = 0;
		}
	}
	
 if(Control_Info.Shoot_Flag == 1){
	
	Control_Info.Tigger_Output[0] = PID_Calculate(&PID_Trigger, Control_Info.Tigger.Tigger_Speed, Toggle_Motor.Data.Velocity);
	Control_Info.Tigger_Output[0] = Control_Info.Tigger_Output[0];
	}else{
	
	Control_Info.Tigger_Output[0] = 0;
	
	}
	
	Control_Info.Tigger.Angle = Toggle_Motor.Data.Angle;
	
	}
		
}
	
if(Referee_System_Info.robot_status.mains_power_shooter_output == 0){

  Control_Info.Tigger.Angle = 0;
	Control_Info.Tigger.Tigger_Speed = 0;

}else {

	Control_Info.Tigger.Angle = Control_Info.Tigger.Angle;
	Control_Info.Tigger.Tigger_Speed = 	Control_Info.Tigger.Tigger_Speed;
}

}

void get_chassis_power_and_buffer(float *power, uint16_t *buffer, uint16_t *powmax)
{

	*power = Power_Info.Chassmis_Power;
	*buffer = Referee_System_Info.power_heat_data.buffer_energy;
	*powmax = Referee_System_Info.robot_status.chassis_power_limit;
}

static void Power_Control()
{

	get_chassis_power_and_buffer(&Power_Info.Power, &Power_Info.Power_Buffer, &Power_Info.Power_Max);
	
	if(Control_Info.SuperPower_Flag == 0){

	if (Power_Info.Power_Buffer == 60)
	{

		Power_Info.Plimit = 1.f;
		Power_Info.Klimit = 1.f;
	}
	else if (Power_Info.Power_Buffer > 55 && Power_Info.Power_Buffer < 60)
	{

		Power_Info.Plimit = 0.95f;
		Power_Info.Klimit = 0.95f;
	}
	else if (Power_Info.Power_Buffer > 50 && Power_Info.Power_Buffer < 55)
	{

		Power_Info.Plimit = 0.9f;
		Power_Info.Klimit = 0.9f;
	}
	else if (Power_Info.Power_Buffer > 45 && Power_Info.Power_Buffer < 50)
	{

		Power_Info.Plimit = 0.85f;
		Power_Info.Klimit = 0.85f;
	}
	else if (Power_Info.Power_Buffer > 40 && Power_Info.Power_Buffer < 45)
	{

		Power_Info.Plimit = 0.8f;
		Power_Info.Klimit = 0.8f;
	}
	else if (Power_Info.Power_Buffer > 35 && Power_Info.Power_Buffer < 40)
	{

		Power_Info.Plimit = 0.75f;
		Power_Info.Klimit = 0.65f;
	}
	else if (Power_Info.Power_Buffer > 30 && Power_Info.Power_Buffer < 35)
	{

		Power_Info.Plimit = 0.7f;
		Power_Info.Klimit = 0.5f;
	}
	else if (Power_Info.Power_Buffer > 25 && Power_Info.Power_Buffer < 30)
	{

		Power_Info.Plimit = 0.65f;
		Power_Info.Klimit = 0.4f;
	}
	else if (Power_Info.Power_Buffer > 20 && Power_Info.Power_Buffer < 25)
	{

		Power_Info.Plimit = 0.6f;
		Power_Info.Klimit = 0.35f;
	}
	else if (Power_Info.Power_Buffer > 10 && Power_Info.Power_Buffer < 20)
	{

		Power_Info.Plimit = 0.45f;
		Power_Info.Klimit = 0.f;
	}
	else if (Power_Info.Power_Buffer > 0 && Power_Info.Power_Buffer < 10)
	{

		Power_Info.Plimit = 0.00f;
		Power_Info.Klimit = 0.0f;
	}
}else {

	  Power_Info.Plimit = 1.0f;
		Power_Info.Klimit = 1.0f;

}
	if (Control_Info.Control_Spin == CHASSMIS_SPIN)
	{

		Power_Info.VIC_T_Output[0] = Control_Info.Target_Spin_Velocity * Power_Info.Klimit;
		
	}
	else
	{

		Power_Info.VIC_T_Output[0] = Control_Info.Target_Velocity * Power_Info.Klimit;
		Power_Info.Turn_T_Output[0] = Control_Info.L_Leg_Info.Moment.Turn_T * Power_Info.Plimit;
		Power_Info.Turn_T_Output[1] = Control_Info.R_Leg_Info.Moment.Turn_T * Power_Info.Plimit;
		
	}
	
	


	 if (Referee_System_Info.robot_status.chassis_power_limit >= 45)
	{

		Control_Info.Growth_Factor = 0.0011f;
		Control_Info.K_Turn = 800;
		Control_Info.Spin.Target_Speed = 640;
		Control_Info.Spin.Target_Spin_Velocity_MAX = 0.48f;		
		
		Control_Info.Target_Stool_Velocity_MAX = 4000;
		Control_Info.Small_Stool.Spin_Speed = 620;
		

				if(Control_Info.Leg_Length_Mode == CHASSMIS_LEG_HIGH){
				
					Control_Info.Target_Velocity_MAX = 1.5f;	
					Control_Info.K_Stand = 800;
				
				}else{
				
					Control_Info.Target_Velocity_MAX = 1.65f;
					Control_Info.K_Stand = 1000;
				
				}
				
			if(Control_Info.SuperPower_Flag == 1&&Control_Info.Leg_Length_Mode != CHASSMIS_LEG_HIGH){
		
		Control_Info.Target_Velocity_MAX = 2.4f;
		Control_Info.Growth_Factor = 0.0014f;
		Control_Info.Target_Stool_Velocity_MAX = 5000;			
		
		}
		
	}
	
		 if (Referee_System_Info.robot_status.chassis_power_limit >= 55)
	{

		Control_Info.Growth_Factor = 0.001105f;
		Control_Info.K_Turn = 800;
		Control_Info.Spin.Target_Speed = 670;
		Control_Info.Spin.Target_Spin_Velocity_MAX = 0.475f;		
		
		Control_Info.Target_Stool_Velocity_MAX = 4000;
		Control_Info.Small_Stool.Spin_Speed = 660;
		

			if(Control_Info.Leg_Length_Mode == CHASSMIS_LEG_HIGH){
				
					Control_Info.Target_Velocity_MAX = 1.5f;	
						Control_Info.K_Stand = 800;
				
				}else{
				
		    Control_Info.Target_Velocity_MAX = 1.68f;
				Control_Info.K_Stand = 1000;
				
				}
				
			if(Control_Info.SuperPower_Flag == 1&&Control_Info.Leg_Length_Mode != CHASSMIS_LEG_HIGH){
		
		     Control_Info.Target_Velocity_MAX = 2.4f;
				 Control_Info.Growth_Factor = 0.0014f;
				 Control_Info.Target_Stool_Velocity_MAX = 5500;	
		
		}
	
	}
	
	 if (Referee_System_Info.robot_status.chassis_power_limit >= 60)
	{

		Control_Info.Growth_Factor = 0.0011f;
		Control_Info.K_Turn = 850;
		Control_Info.Spin.Target_Spin_Velocity_MAX = 0.44f;		
		Control_Info.Spin.Target_Speed = 710;
		
		Control_Info.Target_Stool_Velocity_MAX = 4500;
		Control_Info.Small_Stool.Spin_Speed = 700;
		

				
			   if(Control_Info.Leg_Length_Mode == CHASSMIS_LEG_HIGH){
				
					Control_Info.Target_Velocity_MAX = 1.5f;
		      Control_Info.K_Stand = 800;					 
				
				}else{
				
		    Control_Info.Target_Velocity_MAX = 1.85f;
							Control_Info.K_Stand = 800;
				
				}
				
			if(Control_Info.SuperPower_Flag == 1&&Control_Info.Leg_Length_Mode != CHASSMIS_LEG_HIGH){
		
		      Control_Info.Target_Velocity_MAX = 2.4f;
							Control_Info.Growth_Factor = 0.0015f;
							Control_Info.Target_Stool_Velocity_MAX = 6000;	
		
		}
	}
	
		 if (Referee_System_Info.robot_status.chassis_power_limit >= 70)
	{

		Control_Info.Growth_Factor = 0.0013f;

		Control_Info.K_Turn = 850;
		Control_Info.Spin.Target_Spin_Velocity_MAX = 0.4f;		
		Control_Info.Spin.Target_Speed = 740;
		
		Control_Info.Target_Stool_Velocity_MAX = 5000;
		Control_Info.Small_Stool.Spin_Speed = 750;

			if(Control_Info.Leg_Length_Mode == CHASSMIS_LEG_HIGH){
				
					Control_Info.Target_Velocity_MAX = 1.5f;	
				  Control_Info.K_Stand = 800;
				
				}else{
				
					Control_Info.K_Stand = 1000;
		   		Control_Info.Target_Velocity_MAX = 2.1f;
				
				}
				
			if(Control_Info.SuperPower_Flag == 1&&Control_Info.Leg_Length_Mode != CHASSMIS_LEG_HIGH){
		
		Control_Info.Target_Velocity_MAX = 2.45f;
							Control_Info.Growth_Factor = 0.0014f;
		Control_Info.Target_Stool_Velocity_MAX = 6500;	
		
		}
	}
	
	
	 if (Referee_System_Info.robot_status.chassis_power_limit >= 80)
	{

		Control_Info.Growth_Factor = 0.0013f;

		Control_Info.K_Turn = 900;
		Control_Info.Spin.Target_Speed = 850;		
		
		Control_Info.Spin.Target_Spin_Velocity_MAX = 0.35f;
		Control_Info.Target_Stool_Velocity_MAX = 5500;
		Control_Info.Small_Stool.Spin_Speed = 950;

			if(Control_Info.Leg_Length_Mode == CHASSMIS_LEG_HIGH){
				
				Control_Info.Target_Velocity_MAX = 1.5f;	
				Control_Info.K_Stand = 800;
				
				}else{
				
				Control_Info.K_Stand = 1000;
		   	Control_Info.Target_Velocity_MAX = 2.2;
				
				}
				
			if(Control_Info.SuperPower_Flag == 1&&Control_Info.Leg_Length_Mode != CHASSMIS_LEG_HIGH){
		
		  Control_Info.Target_Velocity_MAX = 2.5f;
		  Control_Info.Growth_Factor = 0.0015f;
			Control_Info.Target_Stool_Velocity_MAX =8600;	
		
		}
	}

	if (Referee_System_Info.robot_status.chassis_power_limit >= 100)
	{

		Control_Info.Growth_Factor = 0.00140f;
		Control_Info.Spin.Target_Speed = 880;		
	  Control_Info.Spin.Target_Spin_Velocity_MAX = 0.3f;

		Control_Info.Small_Stool.Spin_Speed = 1000;
		Control_Info.Target_Stool_Velocity_MAX = 6000;
		

			if(Control_Info.Leg_Length_Mode == CHASSMIS_LEG_HIGH){
				
				Control_Info.Target_Velocity_MAX = 1.5f;	
						Control_Info.K_Stand = 800;
				
				}else{
				
		   	Control_Info.Target_Velocity_MAX = 2.5;
				Control_Info.K_Stand = 1000;
				}
				
		if(Control_Info.SuperPower_Flag == 1&&Control_Info.Leg_Length_Mode != CHASSMIS_LEG_HIGH){
		
		Control_Info.Target_Velocity_MAX = 2.6f;
		Control_Info.Growth_Factor = 0.00160f;
		Control_Info.Target_Stool_Velocity_MAX = 9000;	
		
		}
				
	}
}


