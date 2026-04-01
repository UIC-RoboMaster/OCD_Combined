/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : CAN_Task.c
  * @brief          : CAN task
  * @author         : Yan Yuanbin
  * @date           : 2023/04/27
  * @version        : v1.0
  ******************************************************************************
  * @attention      : None
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "cmsis_os.h"
#include "CAN_Task.h"
#include "Control_Task.h"
#include "Vision_Task.h"
#include "motor.h"
#include "bsp_can.h"
#include "remote_control.h"
#include "INS_Task.h"

static void Gimbal_Pitch_DM_Enable();
/* USER CODE BEGIN Header_CAN_Task */
/**
* @brief Function implementing the StartCANTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_CAN_Task */
bool DM_Reload;   //DMʧ

void CAN_Task(void const * argument)
{
  /* USER CODE BEGIN CAN_Task */
	 TickType_t CAN_Task_SysTick = 0;
//	DM_Motor_Command(&Pitch_TxFrame,&DM_Pitch_Motor,Motor_Enable);
//  osDelay(30);
	

  
  /* Infinite loop */
  for(;;)
  {
//	 CAN_Task_SysTick = osKernelSysTick();
//		
	 Yaw_TxFrame.header.StdId=0x1ff;
	 Yaw_TxFrame.Data[0] = (uint8_t)(Control_Info.SendValue[1]>>8);			
	 Yaw_TxFrame.Data[1] = (uint8_t)(Control_Info.SendValue[1]);	
	 Yaw_TxFrame.Data[2] = (uint8_t)(Control_Info.TriggerValue[0]>>8);
   Yaw_TxFrame.Data[3] = (uint8_t)(Control_Info.TriggerValue[0]);			
	 USER_CAN_TxMessage(&Yaw_TxFrame);
		
//   Shoot_TxFrame.Data[0] = (uint8_t)(Control_Info.ShootValue[0]>>8);
//   Shoot_TxFrame.Data[1] = (uint8_t)(Control_Info.ShootValue[0]);
//	 Shoot_TxFrame.Data[2] = (uint8_t)(Control_Info.ShootValue[1]>>8);
//   Shoot_TxFrame.Data[3] = (uint8_t)(Control_Info.ShootValue[1]);
//	 Shoot_TxFrame.Data[4] = (uint8_t)(Control_Info.ShootValue[2]>>8);
//   Shoot_TxFrame.Data[5] = (uint8_t)(Control_Info.ShootValue[2]);
//   USER_CAN_TxMessage(&Shoot_TxFrame);
	 	
   Send2Chassis_TxFrame.Data[0] =  (uint8_t) ((remote_ctrl.rc_lost)<<4 | (remote_ctrl.rc.s[0])<<2 | (remote_ctrl.rc.s[1]));
	 Send2Chassis_TxFrame.Data[1] =  (uint8_t) (remote_ctrl.rc.ch[3]>> 8);
	 Send2Chassis_TxFrame.Data[2] =  (uint8_t) (remote_ctrl.rc.ch[3] );
	 Send2Chassis_TxFrame.Data[3] =  (uint8_t) (remote_ctrl.rc.ch[2] >>8);
   Send2Chassis_TxFrame.Data[4] =  (uint8_t) (remote_ctrl.rc.ch[2]);
	 Send2Chassis_TxFrame.Data[5] =  (uint8_t) (remote_ctrl.rc.ch[1] >>8);
   Send2Chassis_TxFrame.Data[6] =  (uint8_t) (remote_ctrl.rc.ch[1]);

  USER_CAN_TxMessage(&Send2Chassis_TxFrame);
	
	Gimbal_Pitch_DM_Enable();
	
    osDelay(1);
  }
  /* USER CODE END CAN_Task */
}
static void Gimbal_Pitch_DM_Enable()
{

  if(Control_Info.Gimbal.Mode == GIMBAL_OFF && DM_Reload == 1)
  {
		
	    DM_Motor_Command(&Pitch_TxFrame,&DM_Pitch_Motor, Motor_Disable);  //DMʧ
			
			DM_Reload = 0;
			
  }
	
 if(Control_Info.Gimbal.Mode == CONTROL_NOMAL_CONTROL || Control_Info.Gimbal.Mode == CONTROL_GYR_CONTROL || Control_Info.Gimbal.Mode == GIMBAL_VISION)
  {
		 if(DM_Reload == 0)
		 {
			 
		 DM_Motor_Command(&Pitch_TxFrame,&DM_Pitch_Motor, Motor_Enable);   //DMʹ
			 
		 DM_Reload = 1;
			 
		 }
		
      DM_Motor_CAN_TxMessage(&Pitch_TxFrame,&DM_Pitch_Motor,0,0,0,0,Control_Info.Gimbal.Output.Pitch);
		
   }
 
}

