///* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : Detect_Task.c
  * @brief          : Detect task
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
#include "Detect_Task.h"
#include "Control_Task.h"
#include "ui_g.h"
#include "ui_interface.h"
#include "ui_types.h"
#include "remote_control.h"
#include "bsp_buzzer.h"
#include "bsp_ADC.h"
#include "motor.h"
#include "bsp_can.h"

TickType_t Init_Systick = 0;
TickType_t Comm_Task_SysTick;
/* USER CODE BEGIN Header_Detect_Task */
/**
* @brief Function implementing the StartDetectTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_Detect_Task */

bool Low_Voltage;
bool Board_Communication;
bool Motor_Detection_Can;
int Motor_Single_Detection_Label = 1;

DJI_Motor_Info_Typedef DJI_Motor;

static void Board_Communication_Detection(Remote_Info_Typedef *remote_ctrl);
static void Voltage_H_L_Detection();
static void Chassis_DJ_Motor_CAN_Detection();
static void Chassis_Motor_Single_Can_Detection();

void Detect_Task(void const * argument)
{
  /* USER CODE BEGIN Detect_Task */
    TickType_t Detec_Task_SysTick = 0;
    initVoltageMonitor(&voltage_monitor, 19.0f, 21.0f);
  /* Infinite loop */
  for(;;)
  {
    Detec_Task_SysTick = osKernelSysTick();
	
		Remote_Message_Moniter(&remote_ctrl);
    updateMusicPlayer(&music_player);
    updateVoltageMonitor(&voltage_monitor);
		
//		 if(remote_ctrl.rc.s[0] == 0 || remote_ctrl.rc.s[1] == 0)
//	 {
//	   if(Board_Communication == 0)
//		 {
//		 ItsMyGo();
//			 
//		 Board_Communication = 1;
//			 
//		 }
// 
//	 }
//	 else if(remote_ctrl.rc.s[0] > 0 || remote_ctrl.rc.s[1] > 0)
//	 {
//		 
//	  Board_Communication = 0;
//		 
//	 }
	 
		Board_Communication_Detection(&remote_ctrl);
		Voltage_H_L_Detection();
		Chassis_DJ_Motor_CAN_Detection();
		Chassis_Motor_Single_Can_Detection(1);
		
       osDelay(1);
   }


  /* USER CODE END Detect_Task */
}

static void Board_Communication_Detection(Remote_Info_Typedef *remote_ctrl)    //遥控器丢失检测
{
   if(remote_ctrl->rc.s[0] == 0 || remote_ctrl->rc.s[1] == 0)
	 {
	   if(Board_Communication == 0)
		 {
		 ItsMyGo();		 
		 Board_Communication = 1;
			 
		 }
 
	 }
	 else if(remote_ctrl->rc.s[0] > 0 || remote_ctrl->rc.s[1] > 0)
	 {
		 
	  Board_Communication = 0;
		 
	 }

}



static void Voltage_H_L_Detection()                         //检测电池电压
{
   if(getVoltageStatus(&voltage_monitor) != VOLTAGE_NORMAL)
	 {
	   if(Low_Voltage == 0)
		 {			 
		 UserInitSuccess();
		 Low_Voltage = 1;		
			 
		 }
		 
	 }

}


static void Chassis_DJ_Motor_CAN_Detection()            //对于某个CAN通道的检测
{
   if((Chassis_M_D_Standard.Motor_Detection_Standard[1] == Chassis_M_D_Standard.Motor_Detection_Standard[0]) && Chassis_M_D_Standard.Motor_Detection_Standard_Reload == 1)
	 {
	   if(Motor_Detection_Can == 0)
		 {
		  UserInitSuccess();
						 
		  Motor_Detection_Can = 1;		 
		 }
			 
	 }
	 	Chassis_M_D_Standard.Motor_Detection_Standard[1]=Chassis_M_D_Standard.Motor_Detection_Standard[0];
}



static void Chassis_Motor_Single_Can_Detection(int Motor_Single,DJI_Motor_Info_Typedef *DJI_Motor)   //对于单个电机CAN的检测
{
   if(Motor_Single_Detection_Label == 1)
	 {
	   Chassis_Motor[Motor_Single].DJ_Motor_CAN_Detection.Motor_Single_Detection[0]= Chassis_Motor[Motor_Single].DJ_Motor_CAN_Detection.Motor_Detection;
		 
	    if(Motor_Single_Detection_Label == 2)
			{
			Chassis_Motor[Motor_Single].DJ_Motor_CAN_Detection.Motor_Single_Detection[1] = Chassis_Motor[Motor_Single].DJ_Motor_CAN_Detection.Motor_Single_Detection[0];
			Chassis_Motor[Motor_Single].DJ_Motor_CAN_Detection.Motor_Single_Detection[0]= Chassis_Motor[Motor_Single].DJ_Motor_CAN_Detection.Motor_Detection;	
			
				if(Motor_Single_Detection_Label == 3)
				{
				Chassis_Motor[Motor_Single].DJ_Motor_CAN_Detection.Motor_Single_Detection[2] = Chassis_Motor[Motor_Single].DJ_Motor_CAN_Detection.Motor_Single_Detection[1];	
				Chassis_Motor[Motor_Single].DJ_Motor_CAN_Detection.Motor_Single_Detection[1] = Chassis_Motor[Motor_Single].DJ_Motor_CAN_Detection.Motor_Single_Detection[0];
		  	Chassis_Motor[Motor_Single].DJ_Motor_CAN_Detection.Motor_Single_Detection[0]= Chassis_Motor[Motor_Single].DJ_Motor_CAN_Detection.Motor_Detection;
				if((Chassis_Motor[Motor_Single].DJ_Motor_CAN_Detection.Motor_Single_Detection[0] == Chassis_Motor[Motor_Single].DJ_Motor_CAN_Detection.Motor_Single_Detection[1]) && Chassis_Motor[Motor_Single].DJ_Motor_CAN_Detection.Motor_Single_Detection[1] == Chassis_Motor[Motor_Single].DJ_Motor_CAN_Detection.Motor_Single_Detection[2])
				{
				  UserInitSuccess();
				 
				}
									
				}
						
			}
	    Motor_Single_Detection_Label++;    
	 }
   Motor_Single_Detection_Label++;
}


















//static void Ui_init()
//{
//  if (remote_ctrl.key.set.B == 1)
//  {
//    if (Comm_Task_SysTick % 500 == 0)
//    {

//      Init_Systick = Comm_Task_SysTick;
//    }
//		else if (Comm_Task_SysTick == Init_Systick + 50)
//		{
//		  	ui_init_g_Aim_Group();
//		}
//    else if (Comm_Task_SysTick == Init_Systick + 100)
//		{
//		   ui_init_g_Chassis_Group();
//		}
//		else if (Comm_Task_SysTick == Init_Systick + 150)
//			
//		{
//		  ui_init_g_Fluoroscopy_Group();
//		}
//	    else
//    {

//      ;
//    }	
//		
//	}
//  else
//  {

//    Init_Systick = 0;
//  }
//}


//static void Chassis_Yaw_Angle_Update()
//{
//	
//  float UI_yaw_angle =gyr.test_angle;
//	
//     if (UI_yaw_angle < 0)			 
//      {
//         UI_yaw_angle += 360.0f;
//      }
//       float arc_start = UI_yaw_angle - 20.0f;
//       float arc_end   = UI_yaw_angle + 20.0f;

//      if (arc_start < 0)
//           arc_start += 360.0f;
//      if (arc_end >= 360)
//           arc_end -= 360.0f;
//	
//     ui_g_Chassis_Group_NewArc7->start_angle = (uint16_t)arc_start;
//     ui_g_Chassis_Group_NewArc7->end_angle = (uint16_t)arc_end;

//}

