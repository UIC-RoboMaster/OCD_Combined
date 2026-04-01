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
#include "RLS.h"
#include "Power_Ctrl.h"


static void Control_Init(Chassis_Info_Typedef *Chassis_Info);
static void Control_Measure_Update(Chassis_Info_Typedef *Chassis_Info);
static void Control_Target_Update(Chassis_Info_Typedef *Chassis_Info,float Vx,float Vy,float Wz);
static void Control_Info_Update(Chassis_Info_Typedef *Chassis_Info);
static void Control_OFF(Chassis_Info_Typedef *Chassis_Info);
static void Control_Chassis_Mode_Decision(void);



Chassis_Info_Typedef Chassis_Info;
RLS_Info_TypeDef RLS_Info;
PowerCtrl_Typedef PowerCtrl_Info;
PowerCtrl_Param_Typedef PowerCtrl_Param=
{
  .K1=10000,
  .K2=10000,
  .K3=10000,
  .Err_Lower=0,
  .Err_Upper=0,
  .Power_Max=60,

};





//                                  KP   KI   KD  Alpha Deadband  I_MAX   Output_MAX
static float Chassis_PID_Param[7] = {13.f,0.1f,0.f,0.f,  0.f,      5000.f,  12000.f};

static float Chassis_pid_Param[Chassis_PID_Param_NUM][7]=
{
   [Chassis_LF]= {13.f,0.1f,0.f,0.f,  0.f,  5000.f,  12000.f},
   [Chassis_RF]= {13.f,0.1f,0.f,0.f,  0.f,  5000.f,  12000.f},
   [Chassis_LB]= {13.f,0.1f,0.f,0.f,  0.f,  5000.f,  12000.f},
   [Chassis_RB]= {13.f,0.1f,0.f,0.f,  0.f,  5000.f,  12000.f},

};

static float Gimbal_PID_Param[Gimbal_PID_Param_NUM][7]=
{
   [Gimbal_Yaw_Angle]= {10.f,0.1f,0.f,0.f,  0.f,  5000.f,  12000.f},
   [Gimbal_Yaw_Veloicity]= {10.f,0.1f,0.f,0.f,  0.f,  5000.f,  12000.f},

};

PID_Info_TypeDef Chassis_PID_Info[Chassis_PID_Info_NUM];
PID_Info_TypeDef Gimbal_PID_Info[Gimbal_PID_Info_NUM];
// PID_Info_TypeDef Chassis_LF_PID_Info;
// PID_Info_TypeDef Chassis_RF_PID_Info;
// PID_Info_TypeDef Chassis_LB_PID_Info;
// PID_Info_TypeDef Chassis_RB_PID_Info;
// PID_Info_TypeDef Gimbal_Yaw_Angle_PID_Info;
// PID_Info_TypeDef Gimbal_Yaw_Velocity_PID_Info;
float b;




void Control_Task(void const * argument)
{
  /* USER CODE BEGIN Control_Task */
  TickType_t Control_Task_SysTick = 0;
  
	Control_Init(&Chassis_Info);
	

 /* Infinite loop */
	for(;;)
  {
		Control_Task_SysTick = osKernelSysTick();

		
	  
	
    
     Control_Chassis_Mode_Decision();
    
		
		osDelay(1);
  }
}
  /* USER CODE END Control_Task */










static void Control_Init(Chassis_Info_Typedef *Chassis_Info)
{

  
   PID_Init(&Chassis_PID_Info[LF_PID_Info],PID_POSITION,Chassis_pid_Param[Chassis_LF]);
   PID_Init(&Chassis_PID_Info[RF_PID_Info],PID_POSITION,Chassis_pid_Param[Chassis_RF]);
   PID_Init(&Chassis_PID_Info[LB_PID_Info],PID_POSITION,Chassis_pid_Param[Chassis_LB]);
   PID_Init(&Chassis_PID_Info[RB_PID_Info],PID_POSITION,Chassis_pid_Param[Chassis_RB]);
   PID_Init(&Gimbal_PID_Info[Gimbal_Yaw_Angle_PID_Info],PID_POSITION,Gimbal_PID_Param[Gimbal_Yaw_Angle]);
   PID_Init(&Gimbal_PID_Info[Gimbal_Yaw_Velocity_PID_Info],PID_POSITION,Gimbal_PID_Param[Gimbal_Yaw_Veloicity]);
   PowerCtrl_Init(&PowerCtrl_Info,MACUNUM,0.99999,1e-5,&PowerCtrl_Param);



}





static void Control_Measure_Update(Chassis_Info_Typedef *Chassis_Info)
{

 
  Chassis_Info->Measure.Chassis_Velocity_LF = Chassis_Motor[LF].Data.Velocity;
  Chassis_Info->Measure.Chassis_Velocity_RF = Chassis_Motor[RF].Data.Velocity;
  Chassis_Info->Measure.Chassis_Velocity_LB = Chassis_Motor[LB].Data.Velocity;
  Chassis_Info->Measure.Chassis_Velocity_RB = Chassis_Motor[RB].Data.Velocity;
  

}

static void Control_Target_Update(Chassis_Info_Typedef *Chassis_Info,float Vx,float Vy,float Wz)
{

 
  Chassis_Info->Target.Chassis_Velocity_LF = +Vx+Vy+Wz;
  Chassis_Info->Target.Chassis_Velocity_RF = -Vx-Vy+Wz;
  Chassis_Info->Target.Chassis_Velocity_LB = -Vx+Vy+Wz;
  Chassis_Info->Target.Chassis_Velocity_RB = +Vx-Vy+Wz;

}
static void Control_OFF(Chassis_Info_Typedef *Chassis_Info)
{
 
  Chassis_Info->Target.Chassis_Velocity_LF =0; 
  Chassis_Info->Target.Chassis_Velocity_RF =0;
  Chassis_Info->Target.Chassis_Velocity_LB =0;
  Chassis_Info->Target.Chassis_Velocity_RB =0;

}

static void Control_Info_Update(Chassis_Info_Typedef *Chassis_Info)
{
  
  

  Chassis_Info->Output.Chassis_Velocity_LF=PID_Calculate(&Chassis_PID_Info[LF_PID_Info], Chassis_Info->Target.Chassis_Velocity_LF, Chassis_Info->Measure.Chassis_Velocity_LF);
  Chassis_Info->Output.Chassis_Velocity_RF=PID_Calculate(&Chassis_PID_Info[RF_PID_Info], Chassis_Info->Target.Chassis_Velocity_RF, Chassis_Info->Measure.Chassis_Velocity_RF);
  Chassis_Info->Output.Chassis_Velocity_RF=PID_Calculate(&Chassis_PID_Info[LB_PID_Info], Chassis_Info->Target.Chassis_Velocity_LB, Chassis_Info->Measure.Chassis_Velocity_LB);  
  Chassis_Info->Output.Chassis_Velocity_RF=PID_Calculate(&Chassis_PID_Info[RB_PID_Info], Chassis_Info->Target.Chassis_Velocity_RB, Chassis_Info->Measure.Chassis_Velocity_RB);
   
  Chassis_Info->SendValue.Chassis_LF=(int16_t)Chassis_Info->Output.Chassis_Velocity_LF;
  Chassis_Info->SendValue.Chassis_RF=(int16_t)Chassis_Info->Output.Chassis_Velocity_RF;
  Chassis_Info->SendValue.Chassis_LB=(int16_t)Chassis_Info->Output.Chassis_Velocity_LB;
  Chassis_Info->SendValue.Chassis_RB=(int16_t)Chassis_Info->Output.Chassis_Velocity_RB;



   

	
}


static void Control_Chassis_Mode_Decision(void)
{
	
	
	
  if(Chassis_Mode.Working==1)
	{
  /**********************************************************跟随*****************************************************/	
	   if(Chassis_Mode.Follow==1)
	{

    Gimbal_Coordinate_System.diff_angle=Gimbal_Motor[Yaw].Data.Angle-b;
    if(Gimbal_Coordinate_System.diff_angle>180)
		{
		  Gimbal_Coordinate_System.diff_angle-=360;
		}
		if(Gimbal_Coordinate_System.diff_angle<-180)
		{

		 Gimbal_Coordinate_System.diff_angle+=360;

		}
		
    PID_Calculate(&Gimbal_PID_Info[Gimbal_Yaw_Angle_PID_Info],0,Gimbal_Coordinate_System.diff_angle);
    Gimbal_Coordinate_System.Wz=PID_Calculate(&Gimbal_PID_Info[Gimbal_Yaw_Velocity_PID_Info],Gimbal_PID_Info[Gimbal_Yaw_Angle_PID_Info].Output,Gimbal_Motor[Yaw].Data.Velocity);

    Control_Target_Update(&Chassis_Info,Gimbal_Coordinate_System.Vx,Gimbal_Coordinate_System.Vy,Gimbal_Coordinate_System.Wz);


  }

  if(Chassis_Mode.Top==1)
  {
    Gimbal_Coordinate_System.Wz=2000; 
    Chassis_Info.Target.Vx =Gimbal_Coordinate_System.Vx*cos(Gimbal_Coordinate_System.diff_angle*DegreesToRadians)-Gimbal_Coordinate_System.Vy *sin(Gimbal_Coordinate_System.diff_angle*DegreesToRadians);
    Chassis_Info.Target.Vy =Gimbal_Coordinate_System.Vx*sin(Gimbal_Coordinate_System.diff_angle*DegreesToRadians)+Gimbal_Coordinate_System.Vy *sin(Gimbal_Coordinate_System.diff_angle*DegreesToRadians);
    
    Control_Target_Update(&Chassis_Info,Gimbal_Coordinate_System.Vx,Gimbal_Coordinate_System.Vy,Gimbal_Coordinate_System.Wz);

  }


  }
  if(Chassis_Mode.Working==0)
  {

    Control_OFF(&Chassis_Info);

  }
	
	
	
	
	 Control_Measure_Update(&Chassis_Info);
	

  Control_Info_Update(&Chassis_Info);


}

static void Chassis_Control_Power(Chassis_Info_Typedef*Chassis_Info)
{

  PowerCtrl(&PowerCtrl_Info,&Chassis_PID_Info,&Chassis_Motor);
  Chassis_Info->SendValue.Chassis_LF=(int16_t)PowerCtrl_Info.Output[0];
  Chassis_Info->SendValue.Chassis_RF=(int16_t)PowerCtrl_Info.Output[1];
  Chassis_Info->SendValue.Chassis_LB=(int16_t)PowerCtrl_Info.Output[2];
  Chassis_Info->SendValue.Chassis_RB=(int16_t)PowerCtrl_Info.Output[3];


}







