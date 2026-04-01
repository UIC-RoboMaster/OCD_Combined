/**
  ******************************************************************************
  * @file           : CAN_Task.c
  * @brief          : CAN task
  * @author         : GrassFam Wang
  * @date           : 2025/1/22
  * @version        : v1.1
  ******************************************************************************
  * @attention      : None
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "cmsis_os.h"
#include "CAN_Task.h"
#include "Control_Task.h"
#include "INS_Task.h"
#include "motor.h"
#include "bsp_can.h"
#include "remote_control.h"
#include "Control_Task.h"

/* USER CODE BEGIN Header_CAN_Task */
/**
* @brief Function implementing the StartCANTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_CAN_Task */

void CAN_Task(void const * argument)
{
  /* USER CODE BEGIN CAN_Task */
	
	TickType_t CAN_Task_SysTick = 0;

	DM_Motor_Command(&DM_Motor_CAN_TxFrame[0],&DM_Motor[0],Motor_Enable);
  osDelay(30);
	DM_Motor_Command(&DM_Motor_CAN_TxFrame[1],&DM_Motor[1],Motor_Enable);
  osDelay(30);
  DM_Motor_Command(&DM_Motor_CAN_TxFrame[2],&DM_Motor[2],Motor_Enable);
  osDelay(30);
	
  /* Infinite loop */
  for(;;)
  {
		CAN_Task_SysTick = osKernelSysTick();
   
   DM_Motor_CAN_TxMessage(&DM_Motor_CAN_TxFrame[0],&DM_Motor[0],0,0,0,0,0);
	 DM_Motor_CAN_TxMessage(&DM_Motor_CAN_TxFrame[1],&DM_Motor[1],0,0,0,0,0);
   DM_Motor_CAN_TxMessage(&DM_Motor_CAN_TxFrame[2],&DM_Motor[2],0,0,0,0,0);

	 DJI_Motor_CAN_TxFrame[0].Data[0] = (uint8_t)(Control_Info.SendValue[0]>>8);	
	 DJI_Motor_CAN_TxFrame[0].Data[1] = (uint8_t)(Control_Info.SendValue[0]);	
	 DJI_Motor_CAN_TxFrame[0].Data[2] = (uint8_t)(Control_Info.SendValue[1]>>8);	
	 DJI_Motor_CAN_TxFrame[0].Data[3] = (uint8_t)(Control_Info.SendValue[1]);	
	 DJI_Motor_CAN_TxFrame[0].Data[4] = (uint8_t)(Control_Info.SendValue[2]>>8);	
	 DJI_Motor_CAN_TxFrame[0].Data[5] = (uint8_t)(Control_Info.SendValue[2]);	
	 DJI_Motor_CAN_TxFrame[0].Data[6] = (uint8_t)(Control_Info.SendValue[3]>>8);	
	 DJI_Motor_CAN_TxFrame[0].Data[7] = (uint8_t)(Control_Info.SendValue[3]);	
	 USER_CAN_TxMessage(&DJI_Motor_CAN_TxFrame[0]);

   if(CAN_Task_SysTick % 2 == 0){
	 
	 //500Hz发送 请保证所有任务osDelay(1)
	 
	 }
		
	  osDelay(1);
  } 		
		
		

 

 	 
}
  /* USER CODE END CAN_Task */

   
	



