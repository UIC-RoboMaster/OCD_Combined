#include "cmsis_os.h"
#include "Chassis_Task.h"
#include "pid.h"
#include "arm_math.h"
#include "INS_Task.h"
#include "ramp.h"

#define Radian 0.01745329251994329576923690768489
#define Transform_Angle 0.0439453125

Chassis_Info_Typedef Chassis_Info;
PID_Info_TypeDef Chassis_Pid[7];



float  a,b,c,d,
	
Chassis_Pid_Para[][6] = {
    [Chassis] =      {18,   0.1f,   0, 0, 2000, 12000},       
	[Yaw_Position] = {12,   0,   0, 0, 2000, 10000},
	[Yaw_Speed] =    {8,   0,   0, 0, 2000, 10000},
	[Yaw_Spin] =     {15,   0.3,   0, 0, 2000, 10000},
	};


static void Chassis_Init(void);
static void Solve(void);
static void Chassis_ON(void);
static void Chassis_OFF(void);

void Chassis_Task(void const * argument)
{
  /* USER CODE BEGIN Chassis_Task */
	Chassis_Init();
  /* Infinite loop */
  for(;;)
  {
	   Solve();
	  if(Chassis_Info.Mode!=Disable)
		 Chassis_ON();
	  else 
		  Chassis_OFF();
		  
    osDelay(1);
  }
  /* USER CODE END Chassis_Task */
}



void Chassis_Init(void)
{			
				PID_Init(&Chassis_Pid[LF], PID_POSITION ,  Chassis_Pid_Para[Chassis]);  
				PID_Init(&Chassis_Pid[LB], PID_POSITION ,  Chassis_Pid_Para[Chassis]);  
				PID_Init(&Chassis_Pid[RB], PID_POSITION ,  Chassis_Pid_Para[Chassis]);  
				PID_Init(&Chassis_Pid[RF], PID_POSITION ,  Chassis_Pid_Para[Chassis]);  
				PID_Init(&Chassis_Pid[YAW_Position], PID_POSITION ,  Chassis_Pid_Para[Yaw_Position]);  
				PID_Init(&Chassis_Pid[YAW_Speed ], PID_POSITION ,  Chassis_Pid_Para[Yaw_Speed]); 
				PID_Init(&Chassis_Pid[YAW_Spin], PID_POSITION ,  Chassis_Pid_Para[Yaw_Spin]); 
				Chassis_Info.Midangle=133.022461;
				Chassis_Info.Move.Vspin=100;
	
}


void Solve(void)
{
						Chassis_Info.Mode=Comm_Info.mode;
	
	                    Chassis_Info.Angle_Gap=(GIMBAL_Motor[YAW].Data.encoder *Transform_Angle)-Chassis_Info.Midangle;
						if(Chassis_Info.Angle_Gap>=180)
								Chassis_Info.Angle_Gap-=360;
						else if(Chassis_Info.Angle_Gap<-180)
								Chassis_Info.Angle_Gap+=360;
						
						Chassis_Info.Transform.Cos=arm_cos_f32(Chassis_Info.Angle_Gap*Radian);
						Chassis_Info.Transform.Sin=arm_sin_f32(Chassis_Info.Angle_Gap*Radian);
						Chassis_Info.Move.Raw.Vx=(Comm_Info.Move.Vx*Chassis_Info.Transform.Cos-Comm_Info.Move.Vy*Chassis_Info.Transform.Sin)*6.f;
						Chassis_Info.Move.Raw.Vy=(Comm_Info.Move.Vx*Chassis_Info.Transform.Sin+Comm_Info.Move.Vy*Chassis_Info.Transform.Cos)*6.f;
						
						
						if(Chassis_Info.Mode==Follow)
						{
							if(Chassis_Info.Angle_Gap>90)
								Chassis_Info.Angle_Gap-=180;
							else if (Chassis_Info.Angle_Gap<-90)
								Chassis_Info.Angle_Gap+=180;
							f_PID_Calculate(&Chassis_Pid[YAW_Position],0,Chassis_Info.Angle_Gap);
						Chassis_Info.Move.Raw.Vw=f_PID_Calculate(&Chassis_Pid[YAW_Speed],Chassis_Pid[YAW_Position].Output,INS_Info.yaw_gyro)*0.5;
//							Chassis_Info.Move.Course=INS_Info.yaw_tolangle;
						}
						else if(Chassis_Info.Mode==Spin)
						{
//						 Chassis_Info.Move.Vw=500;
							 Chassis_Info.Move.Raw.Vw=f_PID_Calculate(&Chassis_Pid[YAW_Spin],Chassis_Info.Move.Vspin,INS_Info.yaw_gyro)*0.5;
//						 Chassis_Info.Move.Course=INS_Info.yaw_tolangle;
						}
						else if(Chassis_Info.Mode==Lock)
						{ 
							Chassis_Info.Move.Raw.Vw=0;
//							Chassis_Info.Move.Vw=f_PID_Calculate(&Chassis_Pid[YAW_Position],Chassis_Info.Move.Course,INS_Info.yaw_tolangle);
//////						Chassis_Info.Move.Vw=f_PID_Calculate(&Chassis_Pid[YAW_Speed],Chassis_Pid[YAW_Position].Output,INS_Info.yaw_gyro);
						}
						
				         Chassis_Info.Move.Vx=  f_Ramp_Calc(Chassis_Info.Move.Vx,Chassis_Info.Move.Raw.Vx,10);
						 Chassis_Info.Move.Vy=  f_Ramp_Calc(Chassis_Info.Move.Vy,Chassis_Info.Move.Raw.Vy,10);
						 Chassis_Info.Move.Vw=  f_Ramp_Calc(Chassis_Info.Move.Vw,Chassis_Info.Move.Raw.Vw,15);
					  
						 Chassis_Info.Move.V[LF] = ( Chassis_Info.Move.Vx +Chassis_Info.Move.Vy +Chassis_Info.Move.Vw);
						 Chassis_Info.Move.V[LB] = (-Chassis_Info.Move.Vx +Chassis_Info.Move.Vy +Chassis_Info.Move.Vw);
						 Chassis_Info.Move.V[RB] = (-Chassis_Info.Move.Vx -Chassis_Info.Move.Vy +Chassis_Info.Move.Vw);
						 Chassis_Info.Move.V[RF] = ( Chassis_Info.Move.Vx -Chassis_Info.Move.Vy +Chassis_Info.Move.Vw);
	
	
//	b=Chassis_Info.Output[LF];
	
	
			
}


void Chassis_ON(void)
{

						Chassis_Info.Output[LF]		=   f_PID_Calculate(&Chassis_Pid[LF], Chassis_Info.Move.V[LF],CHASSIS_Motor[LF].Data.velocity);
						Chassis_Info.Output[LB]		=   f_PID_Calculate(&Chassis_Pid[LB], Chassis_Info.Move.V[LB],CHASSIS_Motor[LB].Data.velocity);
						Chassis_Info.Output[RB]		=   f_PID_Calculate(&Chassis_Pid[RB], Chassis_Info.Move.V[RB],CHASSIS_Motor[RB].Data.velocity);
						Chassis_Info.Output[RF]		=   f_PID_Calculate(&Chassis_Pid[RF], Chassis_Info.Move.V[RF],CHASSIS_Motor[RF].Data.velocity);

	a=CHASSIS_Motor[0].Data.velocity;
	b=Chassis_Info.Output[LF];
	c=Chassis_Info.Output[RB];
//	d=Chassis_Info.Output[RF];
}

//void Chassis_Spin(void)
//{




//}

//void Chassis_Lock(void)
//{




//}




void Chassis_OFF(void)
{

					Chassis_Info.Output[0]=0;
					Chassis_Info.Output[1]=0;
					Chassis_Info.Output[2]=0;
					Chassis_Info.Output[3]=0;
					Chassis_Info.Move.Course=INS_Info.yaw_tolangle;
		a=GIMBAL_Motor[YAW].Data.encoder *Transform_Angle;
}

