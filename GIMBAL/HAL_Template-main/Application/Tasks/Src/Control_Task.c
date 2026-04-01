#include "Control_Task.h"
#include "bsp_can.h"
#include "cmsis_os.h"
#include "Motor.h"
#include "pid.h"
#include "CAN_Task.h"
#include "remote_control.h"
#include "math.h"
#include "INS_Task.h"
#include "Vision_Task.h"
Gimbal_Info_Typetef Gimbal_Info;

PID_Info_TypeDef PID_Shoot[2];
PID_Info_TypeDef PID_Trigger;

PID_Info_TypeDef PID_Pitch[2];
PID_Info_TypeDef PID_Yaw[2];
 
PID_Info_TypeDef PID_Vision_YAW[2];
PID_Info_TypeDef PID_Vision_Pitch[2];

float PID_Pitch_Param[6] = {1.2f, 0, 0.1, 0.1, 5.f, 30.f};
float PID_Pitch_Param1[6] = {-0.8f, 0.1f, 0, 0, 2.5f, 7.f};

float PID_Yaw_Param[6] = {1.f, 0.f, 0.1f, 0, 0.f, 50.f};
float PID_Yaw_Param1[6] = {2.f, 0.1f, 0, 0, 1.2f, 3.f};

//float PID_Yaw_Param[6] = {0.5f, 0.f, 0.1f, 0, 0.f, 50.f};
//float PID_Yaw_Param1[6] = {1.f, 0.1f, 0, 0, 1.2f, 3.f};

float PID_Pitch_Vision_Angle_Param[6] = {1.2f, 0.001f, 10.f, 0.001f, 1000.f, 200.f};
float PID_Pitch_Vision_Velocity_Param[6] = {-0.8f, 0.1f, 0, 0, 2.5f, 7.f};

float PID_Yaw_Vision_Angle_Param[6] = {1.f, 0.f, 0.1f, 0, 0.f, 50.f};
float PID_Yaw_Vision_Velocity_Param[6] = {2.f, 0.1f, 0, 0, 1.2f, 3.f};

float PID_Shoot_Param[6] = {15.f, 0.1f, 0, 0, 5000.f, 12000.f};
float PID_Trigger_Param[6] = {10.f, 0.1f, 0, 0, 5000.f, 12000.f};

void Limit_Angle(float *Input, float Max, float Min);

void Gimbal_Task();
void Gimbal_Init();
void Gimbal_Mode_Control();
void Shoot_Mode_Control();
void Shoot_Control();

void Control_Task(void const *argument)
{
	/* USER CODE BEGIN Control_Task */
	TickType_t systick = 0;
	PID_Init(&PID_Pitch[0], PID_POSITION, PID_Pitch_Param);
	PID_Init(&PID_Pitch[1], PID_POSITION, PID_Pitch_Param1);
	PID_Init(&PID_Yaw[0], PID_POSITION, PID_Yaw_Param);
	PID_Init(&PID_Yaw[1], PID_POSITION, PID_Yaw_Param1);
	PID_Init(&PID_Shoot[0], PID_POSITION, PID_Shoot_Param);
	PID_Init(&PID_Shoot[1], PID_POSITION, PID_Shoot_Param);
	PID_Init(&PID_Trigger, PID_POSITION, PID_Trigger_Param);
	PID_Init(&PID_Vision_YAW[0], PID_POSITION, PID_Yaw_Vision_Angle_Param);
	PID_Init(&PID_Vision_YAW[1], PID_POSITION, PID_Yaw_Vision_Velocity_Param);
	PID_Init(&PID_Vision_Pitch[0], PID_POSITION, PID_Pitch_Vision_Angle_Param);
	PID_Init(&PID_Vision_Pitch[1], PID_POSITION, PID_Pitch_Vision_Velocity_Param);

	Gimbal_Info.Target.Pitch_Angle = INS_Info.pit_angle;
	Gimbal_Info.Target.Yaw_Angle = INS_Info.yaw_angle;
	/* Infinite loop */
	for (;;)
	{
		Gimbal_Mode_Control();
		Shoot_Mode_Control();
		Gimbal_Task();
		Shoot_Control();

		osDelay(1);
	}
	/* USER CODE END Control_Task */
}

void Limit_Angle(float *Input, float Max, float Min)
{
	if ((*Input) < (Min))
	{
		(*Input) = (Min);
	}
	else if ((*Input) > (Max))
	{
		(*Input) = (Max);
	}
}

void Gimbal_Mode_Control()
{

	if (remote_ctrl.rc_lost == 0)
	{

		if(remote_ctrl.rc.s[0]==1&&remote_ctrl.rc.s[1]==1){
		
	   Gimbal_Info.Control_Mode = Gimbal_KeyBoard;
		
		}else {
		
		Gimbal_Info.Control_Mode = Gimbal_Remote;
		
		}
		
		if(Gimbal_Info.Control_Mode == Gimbal_Remote){
		
				if (remote_ctrl.rc.s[0] == 1)
		{

			Gimbal_Info.Gimbal_Mode = Gimbal_Vision;
		}
		else if (remote_ctrl.rc.s[0] == 3)
		{

			Gimbal_Info.Gimbal_Mode = Gimbal_Enable;
			
		}
		else if (remote_ctrl.rc.s[0] == 2)
		{

			Gimbal_Info.Gimbal_Mode = Gimbal_WEAK;
		}
	}
		else if(Gimbal_Info.Control_Mode == Gimbal_KeyBoard){
	
	if(remote_ctrl.mouse.press_r == 1) Gimbal_Info.Gimbal_Mode =Gimbal_Vision;
			
			else Gimbal_Info.Gimbal_Mode = Gimbal_Enable;
	
    	}

		
    }else Gimbal_Info.Gimbal_Mode = Gimbal_WEAK;
}
void Gimbal_Task()
{
	if (Gimbal_Info.Control_Mode == Gimbal_Remote)
	{

	if (Gimbal_Info.Gimbal_Mode == Gimbal_Enable)
	{

		Gimbal_Info.Target.Yaw_Angle += -remote_ctrl.rc.ch[0] * 0.00030f;
		Gimbal_Info.Target.Pitch_Angle += -remote_ctrl.rc.ch[1] * 0.0004f;
	}
	else if (Gimbal_Info.Gimbal_Mode == Gimbal_Vision)
	{
	
		if (Gimbal_Info.Vision.Distance != -1)
		{

			if(Gimbal_Info.Vision.Distance ==0){
			
			Gimbal_Info.Target.Yaw_Angle =   Gimbal_Info.Target.Last_Pitch_Angle;
			Gimbal_Info.Target.Pitch_Angle = Gimbal_Info.Target.Last_Yaw_Angle;
			
			}else{
				
			Gimbal_Info.Target.Yaw_Angle = Gimbal_Info.Vision.Target_Yaw;
			Gimbal_Info.Target.Pitch_Angle = Gimbal_Info.Vision.Target_Pitch;
			Gimbal_Info.Target.Last_Pitch_Angle = Gimbal_Info.Vision.Target_Yaw;
	    Gimbal_Info.Target.Last_Yaw_Angle = Gimbal_Info.Vision.Target_Pitch;
				
			}
		}
		else
		{

			Gimbal_Info.Target.Yaw_Angle =   Gimbal_Info.Target.Last_Pitch_Angle;
			Gimbal_Info.Target.Pitch_Angle = Gimbal_Info.Target.Last_Yaw_Angle;
		}
		
	}else if (Gimbal_Info.Gimbal_Mode == Gimbal_WEAK)
	{

		Gimbal_Info.Target.Yaw_Angle = Gimbal_Info.Measure.Yaw_Angle;
		Gimbal_Info.Target.Pitch_Angle = Gimbal_Info.Measure.Pitch_Angle;
	}

	
		Gimbal_Info.Target.Last_Pitch_Angle	=Gimbal_Info.Target.Yaw_Angle  ;
		Gimbal_Info.Target.Last_Yaw_Angle	=Gimbal_Info.Target.Pitch_Angle  ;
}
	else if(Gimbal_Info.Control_Mode == Gimbal_KeyBoard){
		
		if(Gimbal_Info.Gimbal_Mode == Gimbal_Enable)
		{
			
		Gimbal_Info.Target.Yaw_Angle += -remote_ctrl.mouse.x*0.0004f;
	  Gimbal_Info.Target.Pitch_Angle += -remote_ctrl.mouse.y*0.0004f;
		
		}else if(Gimbal_Info.Gimbal_Mode == Gimbal_Vision){
		
		if (Gimbal_Info.Vision.Distance != -1)
		{

			if(Gimbal_Info.Vision.Distance ==0){
			
			Gimbal_Info.Target.Yaw_Angle =   Gimbal_Info.Target.Last_Pitch_Angle;
			Gimbal_Info.Target.Pitch_Angle = Gimbal_Info.Target.Last_Yaw_Angle;
			
			}else{
				
			Gimbal_Info.Target.Yaw_Angle = Gimbal_Info.Vision.Target_Yaw;
			Gimbal_Info.Target.Pitch_Angle = Gimbal_Info.Vision.Target_Pitch;
			Gimbal_Info.Target.Last_Pitch_Angle = Gimbal_Info.Vision.Target_Yaw;
	    Gimbal_Info.Target.Last_Yaw_Angle = Gimbal_Info.Vision.Target_Pitch;
				
			}
		}
		else
		{

			Gimbal_Info.Target.Yaw_Angle =   Gimbal_Info.Target.Last_Pitch_Angle;
			Gimbal_Info.Target.Pitch_Angle = Gimbal_Info.Target.Last_Yaw_Angle;
		}
		
		}
		
	
	
	}else Gimbal_Info.Control_Mode = Gimbal_WEAK;

   Limit_Angle(&Gimbal_Info.Target.Pitch_Angle,33.f,-15.f);


	if (Gimbal_Info.Gimbal_Mode == Gimbal_Enable)
	{

		f_PID_Calculate(&PID_Pitch[0], Gimbal_Info.Target.Pitch_Angle, INS_Info.pit_angle);
		Gimbal_Info.Pitch_Output = f_PID_Calculate(&PID_Pitch[1], PID_Pitch[0].Output, INS_Info.gyro[1]);

		f_PID_Calculate(&PID_Yaw[0], Gimbal_Info.Target.Yaw_Angle, INS_Info.yaw_tolangle);
		Gimbal_Info.Yaw_Output = f_PID_Calculate(&PID_Yaw[1], PID_Yaw[0].Output, INS_Info.gyro[2]);
	}
	else if (Gimbal_Info.Gimbal_Mode == Gimbal_Vision)
	{

		f_PID_Calculate(&PID_Vision_Pitch[0], Gimbal_Info.Target.Pitch_Angle, INS_Info.pit_angle);

		Gimbal_Info.Pitch_Output = f_PID_Calculate(&PID_Vision_Pitch[1], PID_Vision_Pitch[0].Output, INS_Info.gyro[1]);

		f_PID_Calculate(&PID_Vision_YAW[0], Gimbal_Info.Target.Yaw_Angle, INS_Info.yaw_tolangle);

		Gimbal_Info.Yaw_Output = f_PID_Calculate(&PID_Vision_YAW[1], PID_Vision_YAW[0].Output, INS_Info.gyro[2]);
	}
	else if (Gimbal_Info.Gimbal_Mode == Gimbal_WEAK)
	{

		Gimbal_Info.Yaw_Output = 0;
		Gimbal_Info.Pitch_Output = 0;
	}

	if (Gimbal_Info.Target.Yaw_Angle - INS_Info.yaw_tolangle > 180)
		Gimbal_Info.Target.Yaw_Angle -= 360;
	else if (Gimbal_Info.Target.Yaw_Angle - INS_Info.yaw_tolangle < -180)
		Gimbal_Info.Target.Yaw_Angle += 360;

	if (remote_ctrl.rc.s[0] == 2 || remote_ctrl.rc.s[0] == 0)
	{
		Gimbal_Info.Target.Pitch_Angle = INS_Info.pit_angle;
		Gimbal_Info.Target.Yaw_Angle = INS_Info.yaw_angle;

		Gimbal_Info.Pitch_Output = 0;
		Gimbal_Info.Yaw_Output = 0;
	}
}

void Shoot_Mode_Control()
{

	if (remote_ctrl.rc_lost == 0)
	{

		if(Gimbal_Info.Control_Mode == Gimbal_Remote){
		
		if (remote_ctrl.rc.s[0] == 2)
		{

			Gimbal_Info.Shoot_Mode = SHOOT_WEAK;
		}
		else if (remote_ctrl.rc.s[0] == 1)
		{

			Gimbal_Info.Shoot_Mode = SHOOT_VISION;
		}
		else if (remote_ctrl.rc.s[0] == 3)
		{

			Gimbal_Info.Shoot_Mode = SHOOT_REMOTE;
		}
	}
	else if(Gimbal_Info.Control_Mode == Gimbal_KeyBoard){
	
	
	
	
	}
		
	}
}

void Shoot_Control()
{
	if(Gimbal_Info.Control_Mode == Gimbal_Remote){

	if (Gimbal_Info.Shoot_Mode != SHOOT_WEAK)
	{

		if (Gimbal_Info.Shoot_Mode == SHOOT_VISION)
		{

			
			if (Gimbal_Info.Vision.Flag == 1)
			{

				Gimbal_Info.Shoot.Target.Tigger_Speed = remote_ctrl.rc.ch[4] * 5;
			}
			else if (Gimbal_Info.Vision.Flag == 0)
			{

				Gimbal_Info.Shoot.Target.Tigger_Speed = 0;
				
			}

		  //Gimbal_Info.Shoot.Target.Tigger_Speed = remote_ctrl.rc.ch[4] * 5;
			Gimbal_Info.Shoot.Target.ShootSpeed = 8000;
			Gimbal_Info.SendValue[0] = f_PID_Calculate(&PID_Trigger, Gimbal_Info.Shoot.Target.Tigger_Speed, SHOOT_Motor[Toggle].Data.velocity);
			Gimbal_Info.SendValue[1] = f_PID_Calculate(&PID_Shoot[0], -Gimbal_Info.Shoot.Target.ShootSpeed, SHOOT_Motor[Left].Data.velocity);
			Gimbal_Info.SendValue[2] = f_PID_Calculate(&PID_Shoot[1], Gimbal_Info.Shoot.Target.ShootSpeed, SHOOT_Motor[Right].Data.velocity);
		}
		else if (Gimbal_Info.Shoot_Mode == SHOOT_REMOTE)
		{
		  if(remote_ctrl.rc.ch[4]<-600){
				
			Gimbal_Info.Shoot.Target.ShootSpeed = 7000;
			Gimbal_Info.Shoot.Target.Tigger_Speed = remote_ctrl.rc.ch[4]*5;
			
			Gimbal_Info.SendValue[0] = f_PID_Calculate(&PID_Trigger, Gimbal_Info.Shoot.Target.Tigger_Speed, SHOOT_Motor[Toggle].Data.velocity);			
			Gimbal_Info.SendValue[1] = f_PID_Calculate(&PID_Shoot[0], -Gimbal_Info.Shoot.Target.ShootSpeed, SHOOT_Motor[Left].Data.velocity);
			Gimbal_Info.SendValue[2] = f_PID_Calculate(&PID_Shoot[1], Gimbal_Info.Shoot.Target.ShootSpeed, SHOOT_Motor[Right].Data.velocity);
		
			}else{
			
				Gimbal_Info.Shoot.Target.Tigger_Speed = 0;
      	Gimbal_Info.Shoot.Target.ShootSpeed = 0;
			Gimbal_Info.SendValue[0] = f_PID_Calculate(&PID_Trigger, Gimbal_Info.Shoot.Target.Tigger_Speed, SHOOT_Motor[Toggle].Data.velocity);			
			Gimbal_Info.SendValue[1] = f_PID_Calculate(&PID_Shoot[0], -Gimbal_Info.Shoot.Target.ShootSpeed, SHOOT_Motor[Left].Data.velocity);
			Gimbal_Info.SendValue[2] = f_PID_Calculate(&PID_Shoot[1], Gimbal_Info.Shoot.Target.ShootSpeed, SHOOT_Motor[Right].Data.velocity);
			
			}
		}
	}
	else
	{

		Gimbal_Info.Shoot.Target.ShootSpeed = 0;
		Gimbal_Info.Shoot.Target.Tigger_Speed = 0;
		Gimbal_Info.SendValue[0] = f_PID_Calculate(&PID_Trigger, Gimbal_Info.Shoot.Target.Tigger_Speed, SHOOT_Motor[Toggle].Data.velocity);
		Gimbal_Info.SendValue[1] = f_PID_Calculate(&PID_Shoot[0], -Gimbal_Info.Shoot.Target.ShootSpeed, SHOOT_Motor[Left].Data.velocity);
		Gimbal_Info.SendValue[2] = f_PID_Calculate(&PID_Shoot[1], Gimbal_Info.Shoot.Target.ShootSpeed, SHOOT_Motor[Right].Data.velocity);
		}
	}else if(Gimbal_Info.Control_Mode == Gimbal_KeyBoard){
	
	
		
		
		
		
		
	
	}
}
