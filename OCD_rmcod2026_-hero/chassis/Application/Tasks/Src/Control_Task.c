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
#include "INS_Task.h"

#define Follow_Starting_Angle -132
#define Encoder_Transform_Angle 0.0439453125    //6020编码值转化为角度值
static void Chassis_Mode_Update(Control_Info_Typedef *Control_Info);
static void Control_Init(Control_Info_Typedef *Control_Info);
static void Control_Measure_Update(Control_Info_Typedef *Control_Info);
static void Control_Target_Update(Control_Info_Typedef *Control_Info);
static void Control_Info_Update(Control_Info_Typedef *Control_Info);
static void Chassic_Output_Update(Control_Info_Typedef *Control_Info);

Control_Info_Typedef Control_Info;
//                                  KP   KI   KD  Alpha Deadband  I_MAX   Output_MAX
static float Chassis_PID_Param[7] = {13.f,0.1f,0.f,0.f,  0.f,      5000.f,  6000.f};
static float Chassis_Follow_PID_Param[2][7] = 
	   {
			 [0]={6.0f,0.f,0.f,0.f,0.f,0.f,4000.f},
       [1]={10.f,0.f,0.f,0.f,0.f,1000.f,4000.f}

     };
	float  speed_w;
	float  speed_vx;
	float  speed_vy;

PID_Info_TypeDef Chassis_PID[4];

PID_Info_TypeDef YAW_FOLLOW_CONTROL[2];
		 
Chassia_Calculating_Send SEND;   

Gyroscope gyr;

void Control_Task(void const * argument)
{
  /* USER CODE BEGIN Control_Task */
  TickType_t Control_Task_SysTick = 0;
  
	Control_Init(&Control_Info);
 /* Infinite loop */
	for(;;)
  {
	 Control_Task_SysTick = osKernelSysTick();
	 Chassis_Mode_Update(&Control_Info);
	 Control_Measure_Update(&Control_Info);

	 Control_Target_Update(&Control_Info);
   Control_Info_Update(&Control_Info);
	 Chassis_Calculating_speed(&SEND);
	 Chassic_Output_Update(&Control_Info);

		osDelay(1);
  }
}
  /* USER CODE END Control_Task */

static void Chassis_Mode_Update	(Control_Info_Typedef *Control_Info)
{
  if(remote_ctrl.rc_lost != 1)
 {
	 	if(remote_ctrl.rc.s[0] == 1 && remote_ctrl.rc.s[1] ==3)
		{
		Control_Info->Control_Mode=CONTROL_GYR_CONTROL;               //小陀螺
		}
		if(remote_ctrl.rc.s[0] == 3 && remote_ctrl.rc.s[1] ==3)
		{
		Control_Info->Control_Mode=CONTROL_FOLLOW_CONTROL;             //正常跟随
		}			
		if(remote_ctrl.rc.s[0] == 2 || remote_ctrl.rc.s[1] ==2)
		{
		Control_Info->Control_Mode=CHASSIS_OFF;                        //失能
		}
		
 }

 else
  {
 Control_Info->Control_Mode=CHASSIS_OFF;
  }

}



static void Control_Init(Control_Info_Typedef *Control_Info){

  PID_Init(&Chassis_PID[0],PID_POSITION,Chassis_PID_Param);         //初始化
	PID_Init(&Chassis_PID[1],PID_POSITION,Chassis_PID_Param);
  PID_Init(&Chassis_PID[2],PID_POSITION,Chassis_PID_Param);
	PID_Init(&Chassis_PID[3],PID_POSITION,Chassis_PID_Param);
	PID_Init(&YAW_FOLLOW_CONTROL[0],PID_POSITION,Chassis_Follow_PID_Param[0]);
	PID_Init(&YAW_FOLLOW_CONTROL[1],PID_POSITION,Chassis_Follow_PID_Param[1]);
	
}

static void Control_Measure_Update(Control_Info_Typedef *Control_Info){      //测量值

  Control_Info->Measure.Chassis_LF_Velocity = Chassis_Motor[0].Data.Velocity;
	Control_Info->Measure.Chassis_RF_Velocity = Chassis_Motor[1].Data.Velocity;
	Control_Info->Measure.Chassis_LB_Velocity = Chassis_Motor[2].Data.Velocity;
	Control_Info->Measure.Chassis_RB_Velocity = Chassis_Motor[3].Data.Velocity;
	Control_Info->Measure.YAW_Angle           = DJI_Yaw_Motor.Data.Angle;
}

static void Control_Target_Update(Control_Info_Typedef *Control_Info){
	
	if(Control_Info->Control_Mode == CONTROL_FOLLOW_CONTROL || Control_Info->Control_Mode ==CONTROL_GYR_CONTROL)
	{
  Control_Info->Target.Chassis_LF_Velocity = SEND.V_LF;   //底盘目标值赋值
	Control_Info->Target.Chassis_RF_Velocity = SEND.V_RF;
	Control_Info->Target.Chassis_LB_Velocity = SEND.V_LB;
	Control_Info->Target.Chassis_RB_Velocity = SEND.V_RB;
		
	}
	else
	{
	Control_Info->Target.Chassis_LF_Velocity = 0;   
	Control_Info->Target.Chassis_RF_Velocity = 0;
	Control_Info->Target.Chassis_LB_Velocity = 0;
	Control_Info->Target.Chassis_RB_Velocity = 0;
	
	}
	
}

static void Control_Info_Update(Control_Info_Typedef *Control_Info)
 {
   PID_Calculate(&Chassis_PID[0], Control_Info->Target.Chassis_LF_Velocity, Control_Info->Measure.Chassis_LF_Velocity);   //PID计算四个电机	
	 PID_Calculate(&Chassis_PID[1], Control_Info->Target.Chassis_RF_Velocity, Control_Info->Measure.Chassis_RF_Velocity);
	 PID_Calculate(&Chassis_PID[2], Control_Info->Target.Chassis_LB_Velocity, Control_Info->Measure.Chassis_LB_Velocity);	
	 PID_Calculate(&Chassis_PID[3], Control_Info->Target.Chassis_RB_Velocity, Control_Info->Measure.Chassis_RB_Velocity);

 }

	
//-----------------------------------------------------------------------


void Chassis_Calculating_speed(Chassia_Calculating_Send*sv)         //底盘解算
{

	
	gyr.Angle_Gap= (Control_Info.Measure.YAW_Angle )*DegreesToRadians-350;		
  gyr.Yaw_Angle_380=DJI_Yaw_Motor.Data.Encoder*Encoder_Transform_Angle;
	gyr.Yaw_Angle_180_Difference_Value=gyr.Yaw_Angle_380-Follow_Starting_Angle;
	gyr.Cos = arm_cos_f32(gyr.Yaw_Angle_180_Difference_Value * DegreesToRadians);	
  gyr.Sin = arm_sin_f32(gyr.Yaw_Angle_180_Difference_Value * DegreesToRadians);
	
	
	sv->Kx=4;
  sv->Ky=4;
  sv->Kz=4;
	
	sv->V_LF= sv->Kx*speed_vx + sv->Ky*speed_vy + sv->Kz*speed_w;      
  sv->V_RF=-sv->Kx*speed_vx + sv->Ky*speed_vy + sv->Kz*speed_w;
  sv->V_LB=-sv->Kx*speed_vx - sv->Ky*speed_vy + sv->Kz*speed_w;
  sv->V_RB= sv->Kx*speed_vx - sv->Ky*speed_vy + sv->Kz*speed_w;			
	//——————————————————————————————————————————小陀螺		
	if(Control_Info.Control_Mode == CONTROL_GYR_CONTROL)
	 {	
  float w=1000;		
		 
	gyr.Vx=( remote_ctrl.rc.ch[2]*arm_cos_f32(gyr.Angle_Gap)-remote_ctrl.rc.ch[3]*arm_sin_f32(gyr.Angle_Gap));
	gyr.Vy=( remote_ctrl.rc.ch[2]*arm_sin_f32(gyr.Angle_Gap)+remote_ctrl.rc.ch[3]*arm_cos_f32(gyr.Angle_Gap));
			
	speed_vx=gyr.Vx;
	speed_vy=gyr.Vy;
	speed_w=w;
		    								
		 }
	
	//-------------------------------------------------------------------------------跟随
	else if(Control_Info.Control_Mode == CONTROL_FOLLOW_CONTROL)
		{
			if(gyr.Yaw_Angle_180_Difference_Value >=180.f)           
			{gyr.Yaw_Angle_180_Difference_Value +=-360.f;}
			
			else if (gyr.Yaw_Angle_180_Difference_Value <-180.f)
			{gyr.Yaw_Angle_180_Difference_Value += 360.f;}
			
			if(gyr.Yaw_Angle_180_Difference_Value >=90.f)           
			{gyr.Yaw_Angle_180_Difference_Value +=-180.f;}
			
			else if (gyr.Yaw_Angle_180_Difference_Value <-90.f)
			{gyr.Yaw_Angle_180_Difference_Value += 180.f;}
							
			 YAW_FOLLOW_CONTROL[0].Output=PID_Calculate(&YAW_FOLLOW_CONTROL[0],0,gyr.Yaw_Angle_180_Difference_Value);			
		 
       speed_w=PID_Calculate(&YAW_FOLLOW_CONTROL[1],YAW_FOLLOW_CONTROL[0].Output,DJI_Yaw_Motor.Data.Velocity);
				
	    gyr.Vx=( remote_ctrl.rc.ch[2]*gyr.Cos-remote_ctrl.rc.ch[3]*gyr.Sin);
    	gyr.Vy=( remote_ctrl.rc.ch[2]*gyr.Sin+remote_ctrl.rc.ch[3]*gyr.Cos);
		 
	    speed_vx=gyr.Vx;
	    speed_vy=gyr.Vy;
				 			
		}

	
}



static void Chassic_Output_Update(Control_Info_Typedef *Control_Info)
{
 if(Control_Info->Control_Mode == CONTROL_FOLLOW_CONTROL)
 {
   Control_Info->SendValue[0] = (int16_t)(Chassis_PID[0].Output);
	 Control_Info->SendValue[1] = (int16_t)(Chassis_PID[1].Output);
	 Control_Info->SendValue[2] = (int16_t)(Chassis_PID[2].Output);
	 Control_Info->SendValue[3] = (int16_t)(Chassis_PID[3].Output);
 }

 if(Control_Info->Control_Mode == CONTROL_GYR_CONTROL)
 {
   Control_Info->SendValue[0] = (int16_t)(Chassis_PID[0].Output);
	 Control_Info->SendValue[1] = (int16_t)(Chassis_PID[1].Output);
	 Control_Info->SendValue[2] = (int16_t)(Chassis_PID[2].Output);
	 Control_Info->SendValue[3] = (int16_t)(Chassis_PID[3].Output);
 
 }
 if(Control_Info->Control_Mode == CHASSIS_OFF)
 {
   Control_Info->SendValue[0]=0;	
   Control_Info->SendValue[1]=0;	
   Control_Info->SendValue[2]=0;	
   Control_Info->SendValue[3]=0;
 }
	 
}

