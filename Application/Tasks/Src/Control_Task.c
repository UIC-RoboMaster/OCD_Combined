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
#include "cmsis_os.h"
#include "Control_Task.h"
#include "bsp_uart.h"
#include "remote_control.h"
#include "PID.h"
#include "motor.h"
#include "arm_math.h"
#include "INS_Task.h"
#include "Power_Ctrl.h"
#include "Referee_System.h"

static void Control_Mode_Update(Control_Info_Typedef *Control_Info);
static void Control_Init(Control_Info_Typedef *Control_Info);
static void Control_Measure_Update(Control_Info_Typedef *Control_Info);
static void Control_Target_Update(Control_Info_Typedef *Control_Info);
static void Control_Info_Update(Control_Info_Typedef *Control_Info);
static void Control_Output_Update(Control_Info_Typedef *Control_Info);
float Pow_sup;
Control_Info_Typedef Control_Info;
// //                                  KP   KI   KD  Alpha Deadband  I_MAX   Output_MAX
// static float Chassis_PID_Param[7] = {13.f, 0.1f, 0.f, 0.f, 0.f, 5000.f, 12000.f};
static float Chassis_PID_Param[7] = {12, 0.05, 0, 0, 0, 3000, 10000};
static float Follow_PID_Param[2][7] =
    {
			   [0] = {9.f, 0.f, 0.f, 0.f, 0.f, 10.f, 5000.f},
         [1] = {16.f, 0.f, 0.f, 0.f, 0.f, 1000.f, 6000.f}};
//        [0] = {25.f, 0.f, 0.f, 0.f, 0.f, 10.f, 7000.f},
//        [1] = {10.f, 0.f, 0.f, 0.f, 0.f, 10.f, 10000.f}};
//		  [yaw_angel]={20,0,0,0,10,5000 },
// [yaw_speed]={4.5,0,0,0,10,6000 },
	float pid_power_para[7] = {6, 0, 0,0, 0, 5, 30};
static float Power_Ctrl_Param[5] = {20, 1e-05, 3, 0.0001, 2000};
//	static float Power_Ctrl_Param[5] = {-60, 0.000865f, 3, 0.0001, 2000};
 float Spin_Speed = 5000;
float add=0;
PID_Info_TypeDef Chassis_PID[4];
PID_Info_TypeDef Follow_PID[2];
PID_Info_TypeDef power_pid;
PowerCtrl_Typedef PowerCtrl_Info;
Referee_System_Info_TypeDef Referee_Info;
vofa_frame_typedef test;


void Control_Task(void const *argument)
{
  /* USER CODE BEGIN Control_Task */
  TickType_t Control_Task_SysTick = 0;

  Control_Init(&Control_Info);
  /* Infinite loop */
  for (;;)
  {
    Control_Task_SysTick = osKernelSysTick();
    Control_Mode_Update(&Control_Info);
    Control_Measure_Update(&Control_Info);
    Control_Target_Update(&Control_Info);
    Control_Info_Update(&Control_Info);
    PowerCtrl(&PowerCtrl_Info, Chassis_PID, Chassis_Motor);
    Control_Output_Update(&Control_Info);
    VofaSendMsg(&test,Referee_System_Info.power_heat_data.buffer_energy,SuperCap_Info.Chassis_Power,PowerCtrl_Info.Power_Max,SuperCap_Info.Cap_Percent);
//		VofaSendMsg(&test,INS_Info.Yaw_Gyro/360, Follow_PID[0].Output, Control_Info.Measure.Yaw_Velocity,0);
    //Vofa_Usart_Transmit(Control_Info.Measure.Chassis_Velocity,2.f,3.f,4.f);
//			VofaSendMsg(&test,remote_ctrl.key.set.B, remote_ctrl.key.v, Control_Info.Measure.Yaw_Velocity,0);
    osDelay(1);
  }
}
/* USER CODE END Control_Task */
static void Control_Mode_Update(Control_Info_Typedef *Control_Info)
{

}
static void Control_Init(Control_Info_Typedef *Control_Info)
{

  PID_Init(&Chassis_PID[0], PID_POSITION, Chassis_PID_Param);
  PID_Init(&Chassis_PID[1], PID_POSITION, Chassis_PID_Param);
  PID_Init(&Chassis_PID[2], PID_POSITION, Chassis_PID_Param);
  PID_Init(&Chassis_PID[3], PID_POSITION, Chassis_PID_Param);

  PID_Init(&Follow_PID[0], PID_POSITION, Follow_PID_Param[0]);
  PID_Init(&Follow_PID[1], PID_POSITION, Follow_PID_Param[1]);
  PowerCtrl_Init(&PowerCtrl_Info, MACUNUM, 0.99995f, 1e-5, Power_Ctrl_Param);
	PID_Init(&power_pid, PID_POSITION, pid_power_para);
}

static void Control_Measure_Update(Control_Info_Typedef *Control_Info)
{
  Control_Info->Measure.Yaw_Velocity =DJI_Yaw_Motor.Data.Velocity;
  Control_Info->Measure.Chassis_Velocity[LF] = Chassis_Motor[0].Data.Velocity;
  Control_Info->Measure.Chassis_Velocity[LB] = Chassis_Motor[1].Data.Velocity;
  Control_Info->Measure.Chassis_Velocity[RB] = Chassis_Motor[2].Data.Velocity;
  Control_Info->Measure.Chassis_Velocity[RF] = Chassis_Motor[3].Data.Velocity;
  Control_Info->Measure.Yaw_Angle = DJI_Yaw_Motor.Data.Angle;

}
static void Control_Target_Update(Control_Info_Typedef *Control_Info)
	
{ 
	Control_Info->Chassis_Mode=SuperCap_Info.rbuff[0];
	
  Control_Info->Target.V1 = SuperCap_Info.rxbuff[0] * 10;
  Control_Info->Target.V2 = SuperCap_Info.rxbuff[1] * 10;
  Control_Info->Target.Vx = Control_Info->Target.V1;
  Control_Info->Target.Vy = Control_Info->Target.V2;
  Control_Info->Mid_angle = -105.f;

  Control_Info->Angle_gap = Control_Info->Measure.Yaw_Angle + Control_Info->Mid_angle; //?
  if (Control_Info->Angle_gap >= 180.f)
  {
    Control_Info->Angle_gap -= 360.f;
  }
  else if (Control_Info->Angle_gap <= -180.f)
  {
    Control_Info->Angle_gap += 360.f;
  }
}

static void Control_Info_Update(Control_Info_Typedef *Control_Info)
{
		PID_Calculate(&power_pid, 60, Referee_System_Info.power_heat_data.buffer_energy);
	  
    	if(Referee_System_Info.robot_status.current_HP==0 || Referee_System_Info.robot_status.mains_power_chassis_output==0)
	{
	SuperCap_Info.Enable_flag=0;
	}
	else
	{
		SuperCap_Info.Enable_flag=1;
	}  
//if(SuperCap_Info.Enable_flag==1)	
//{
//	if(SuperCap_Info.Cap_Percent>=60)
//	{
//		Pow_sup=0;
//		add=15;
////			if(Referee_System_Info.power_heat_data.buffer_energy>30)
////	{
////	  Pow_sup=1;
////	
////	}

//	}	
//	else
//{ 
//	Pow_sup=0;
//		add=0;

//}
//}

if(SuperCap_Info.Enable_flag==1)
{
		if(remote_ctrl.key.set.CTRL==1)
		{
			add=30;
	    if(SuperCap_Info.Cap_Percent>=30)
	      {
	        PowerCtrl_Info.Power_Max = Referee_System_Info.robot_status.chassis_power_limit+add;
		      if(Referee_System_Info.power_heat_data.buffer_energy<40)
		        {
			         PowerCtrl_Info.Power_Max = Referee_System_Info.robot_status.chassis_power_limit-power_pid.Output-10;
		
	          	}
	      }
				
         else 
{
PowerCtrl_Info.Power_Max = Referee_System_Info.robot_status.chassis_power_limit+add-power_pid.Output-35;
	add=0;	
}
}
		else{
		add=10;
			 if(SuperCap_Info.Cap_Percent>=60)
	      {
	        PowerCtrl_Info.Power_Max = Referee_System_Info.robot_status.chassis_power_limit+add;
		      if(Referee_System_Info.power_heat_data.buffer_energy<40)
		        {
			         PowerCtrl_Info.Power_Max = Referee_System_Info.robot_status.chassis_power_limit-power_pid.Output-10;
		
	          	}
	      }
				
         else 
             {
               PowerCtrl_Info.Power_Max = Referee_System_Info.robot_status.chassis_power_limit+add-power_pid.Output-20;
	            add=0;	
              }
			
		     }
		
		     }
//PowerCtrl_Info.Power_Max = Referee_System_Info.robot_status.chassis_power_limit-power_pid.Output-5;

  if (Control_Info->Chassis_Mode == CHASSIS_Follow)
  {
    Control_Info->Move.Vx = Control_Info->Target.Vx;
    Control_Info->Move.Vy = Control_Info->Target.Vy;
    PID_Calculate(&Follow_PID[0], 0, Control_Info->Angle_gap);
    Control_Info->Move.Vw = PID_Calculate(&Follow_PID[1], Follow_PID[0].Output, Control_Info->Measure.Yaw_Velocity);
  }
  else if (Control_Info->Chassis_Mode == CHASSIS_IMU)
  {

    Control_Info->COS = arm_cos_f32(Control_Info->Angle_gap * DegreesToRadians);
    Control_Info->SIN = arm_sin_f32(Control_Info->Angle_gap * DegreesToRadians);

    Control_Info->Move.Vx = (Control_Info->Target.Vx * Control_Info->COS) - (Control_Info->Target.Vy * Control_Info->SIN);
    Control_Info->Move.Vy = (Control_Info->Target.Vx * Control_Info->SIN) + (Control_Info->Target.Vy * Control_Info->COS); //?
    Control_Info->Move.Vw = Spin_Speed;

    //  Control_Info->Move.Vw = PID_Calculate(&Follow_PID[1], Spin_Speed, Control_Info->Measure.Yaw_Velocity);
  }



}
static void Control_Output_Update(Control_Info_Typedef *Control_Info)
{

  //- power_pid.Output; //-Pid_SuperCap.Output;
//  Control_Info->Target.Chassis_Velocity[LF] = -Control_Info->Move.Vx + Control_Info->Move.Vy - Control_Info->Move.Vw;
//  Control_Info->Target.Chassis_Velocity[LB] = Control_Info->Move.Vx + Control_Info->Move.Vy - Control_Info->Move.Vw;
//  Control_Info->Target.Chassis_Velocity[RB] = Control_Info->Move.Vx - Control_Info->Move.Vy - Control_Info->Move.Vw;
//  Control_Info->Target.Chassis_Velocity[RF] = -Control_Info->Move.Vx - Control_Info->Move.Vy - Control_Info->Move.Vw;

   Control_Info->Target.Chassis_Velocity[LF] = Control_Info->Move.Vx + Control_Info->Move.Vy +Control_Info->Move.Vw;
   Control_Info->Target.Chassis_Velocity[LB] = -Control_Info->Move.Vx + Control_Info->Move.Vy + Control_Info->Move.Vw ;
   Control_Info->Target.Chassis_Velocity[RB] = -Control_Info->Move.Vx - Control_Info->Move.Vy + Control_Info->Move.Vw;
   Control_Info->Target.Chassis_Velocity[RF] = Control_Info->Move.Vx - Control_Info->Move.Vy + Control_Info->Move.Vw;
  if (Control_Info->Chassis_Mode != CHASSIS_OFF)
  {
    Control_Info->SendValue[0] = PID_Calculate(&Chassis_PID[0], Control_Info->Target.Chassis_Velocity[LF], Control_Info->Measure.Chassis_Velocity[LF]);
    Control_Info->SendValue[1] = PID_Calculate(&Chassis_PID[1], Control_Info->Target.Chassis_Velocity[LB], Control_Info->Measure.Chassis_Velocity[LB]);
    Control_Info->SendValue[2] = PID_Calculate(&Chassis_PID[2], Control_Info->Target.Chassis_Velocity[RB], Control_Info->Measure.Chassis_Velocity[RB]);
    Control_Info->SendValue[3] = PID_Calculate(&Chassis_PID[3], Control_Info->Target.Chassis_Velocity[RF], Control_Info->Measure.Chassis_Velocity[RF]);
  }
  else
  {
    Control_Info->SendValue[0] = 0;
    Control_Info->SendValue[1] = 0;
    Control_Info->SendValue[2] = 0;
    Control_Info->SendValue[3] = 0;

    PowerCtrl_Info.Output[0] = 0;
    PowerCtrl_Info.Output[1] = 0;
    PowerCtrl_Info.Output[2] = 0;
    PowerCtrl_Info.Output[3] = 0;
  }
	if(Referee_System_Info.robot_status.mains_power_chassis_output==0)
	{
	  PowerCtrl_Info.Output[0] = 0;
    PowerCtrl_Info.Output[1] = 0;
    PowerCtrl_Info.Output[2] = 0;
    PowerCtrl_Info.Output[3] = 0;
	
	}
	
}
