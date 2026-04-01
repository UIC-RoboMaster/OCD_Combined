#include "Gimbal_Task.h"
#include "cmsis_os.h"
#include "pid.h"
#include  "remote_control.h"
#include "INS_Task.h"
//#include "Shoot_Task.h"

Gimbal_Info_Typedef Gimbal_Info;
PID_Info_TypeDef Gimbal_Pid[4];

float
Pitch_Angle_Max=30,
Pitch_Angle_Min=-25,

Gimbal_Pid_Para[][6] = {
    [YAW_Angle] =    {80,   0,   0, 0, 2000, 12000},       
    [YAW_Speed] =    {60,   0,   0, 0, 2000, 20000},              
    [PITCH_Angle] =  {100,   0.1,   0, 0, 2000, 20000},             
    [PITCH_Speed] =  {15,   0,   0, 0, 2000, 30000},
};
//Gimbal_Info.Limit.max=0;

static void Gimbal_Pid_Init(void);
static void Solve(void);
static void Gimbal_ON(void );
static void Gimbal_OFF(void );
//static void Gimbal_TX(void);    
static void Limit_Angle(float *Input,float Max,float Min);


void Gimbal_Task(void const * argument)
{
  /* USER CODE BEGIN Gimbal_Task */
	Gimbal_Pid_Init();
  /* Infinite loop */
  for(;;)
  {
		if(remote_ctrl.rc.s[1]==2||remote_ctrl.rc_lost==1)
		{
			Gimbal_OFF();
		}
		else 
		{
			Solve();
			Gimbal_ON();
		}
//		Gimbal_TX();
		
		
    osDelay(1);
  }
  /* USER CODE END Gimbal_Task */
}



void Gimbal_Pid_Init(void)
{
			PID_Init(&Gimbal_Pid[YAW_Angle ], PID_POSITION,  Gimbal_Pid_Para[YAW_Angle]);  
			PID_Init(&Gimbal_Pid[YAW_Speed ], PID_POSITION,  Gimbal_Pid_Para[YAW_Speed]);  
			PID_Init(&Gimbal_Pid[PITCH_Angle ],PID_POSITION, Gimbal_Pid_Para[PITCH_Angle]);  
			PID_Init(&Gimbal_Pid[PITCH_Speed ], PID_POSITION,Gimbal_Pid_Para[PITCH_Speed]);  


}

void Limit_Angle(float *Input,float Max,float Min)
{
	if((*Input) <(Min))
	{(*Input)=(Min);}
	else if((*Input)>(Max))
	{(*Input)=(Max);}
}



void Solve(void)
{
						Gimbal_Info.Target.Yaw_Angle-=remote_ctrl.rc.ch[0]*0.0003f;
						Gimbal_Info.Target.Pitch_Angle-=remote_ctrl.rc.ch[1]*0.00025f;
	                    Limit_Angle(&Gimbal_Info.Target.Pitch_Angle , Pitch_Angle_Max ,Pitch_Angle_Min);	
	
//	         if( remote_ctrl.rc.s[1]==2)
//						Gimbal_Info.Mode = 0;
//					 else Gimbal_Info.Mode =1;
}
void Gimbal_ON(void )
{
											f_PID_Calculate(&Gimbal_Pid[YAW_Angle],Gimbal_Info.Target.Yaw_Angle,INS_Info.yaw_tolangle);
											Gimbal_Info.Output[YAW]= f_PID_Calculate(&Gimbal_Pid[YAW_Speed],Gimbal_Pid[YAW_Angle].Output ,INS_Info.yaw_gyro);
											f_PID_Calculate(&Gimbal_Pid[PITCH_Angle],Gimbal_Info.Target.Pitch_Angle ,INS_Info.rol_angle);
											Gimbal_Info.Output[PITCH]= f_PID_Calculate(&Gimbal_Pid[PITCH_Speed],Gimbal_Pid[PITCH_Angle].Output ,INS_Info.rol_gyro);
											
}
void Gimbal_OFF(void )
{
											Gimbal_Info.Target.Yaw_Angle=INS_Info.yaw_tolangle;
											Gimbal_Info.Target.Pitch_Angle=INS_Info.rol_angle;

											Gimbal_Info.Output[YAW]=0;
											Gimbal_Info.Output[PITCH]=0;
											

}
//void Gimbal_TX(void)
//{
//							/*Shoot_Task  内的内容在此发送给拨弹盘*/
////							Gimbal_Info.TX[6]=(uint8_t)(Shoot_Info.Output[Toggle]>>8);
////							Gimbal_Info.TX[7]=(uint8_t)(Shoot_Info.Output[Toggle]);
//// 

////							 Gimbal_Info.TX[0]=(uint8_t)(Gimbal_Info.Output[0]>>8);
////							 Gimbal_Info.TX[1]=(uint8_t)(Gimbal_Info.Output[0]);
////							 USER_CAN_TxMessage(CAN2,0x1ff,Gimbal_Info.TX,8);
////	
////	
////							 Gimbal_Info.TX[2]=(uint8_t)(Gimbal_Info.Output[1]>>8);
////							 Gimbal_Info.TX[3]=(uint8_t)(Gimbal_Info.Output[1]);
////               USER_CAN_TxMessage(CAN1,0x1ff,Gimbal_Info.TX,8);



//}
