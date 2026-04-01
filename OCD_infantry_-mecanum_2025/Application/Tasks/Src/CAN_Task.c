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
	
	/*初始化系统CAN任务节拍，用于追踪时间周期*/
	TickType_t CAN_Task_SysTick = 0;


  /* Infinite loop */
  for(;;)
  {


    /*osKernelSysTick() 是 FreeRTOS API 函数，
      用来返回系统的当前节拍计数（即系统已经运行了多少个 tick）
      通过调用这个函数，
      可以获得自系统启动以来的节拍计数。 */
		CAN_Task_SysTick = osKernelSysTick();
   
  

    Chassis_TxFrame[CAN_LF].Data[0] = (uint8_t)(Chassis_Info.SendValue.Chassis_LF>>8);
    Chassis_TxFrame[CAN_LF].Data[1] = (uint8_t)(Chassis_Info.SendValue.Chassis_LF);
    Chassis_TxFrame[CAN_RF].Data[2] = (uint8_t)(Chassis_Info.SendValue.Chassis_RF>>8);
    Chassis_TxFrame[CAN_RF].Data[3] = (uint8_t)(Chassis_Info.SendValue.Chassis_RF);
    Chassis_TxFrame[CAN_LB].Data[4] = (uint8_t)(Chassis_Info.SendValue.Chassis_LB>>8);
    Chassis_TxFrame[CAN_LB].Data[5] = (uint8_t)(Chassis_Info.SendValue.Chassis_LB);
    Chassis_TxFrame[CAN_RB].Data[6] = (uint8_t)(Chassis_Info.SendValue.Chassis_RB>>8);
    Chassis_TxFrame[CAN_RB].Data[7] = (uint8_t)(Chassis_Info.SendValue.Chassis_RB);

 
    



    
  USER_CAN_TxMessage(&Chassis_TxFrame[CAN_LF]);
  USER_CAN_TxMessage(&Chassis_TxFrame[CAN_RF]);
  USER_CAN_TxMessage(&Chassis_TxFrame[CAN_LB]);
  USER_CAN_TxMessage(&Chassis_TxFrame[CAN_RB]);


   if(CAN_Task_SysTick % 2 == 0)
   {
	 
	 //500Hz发送 请保证所有任务osDelay(1)
	 
	 }
		
	  osDelay(1);
  } 		
		
		

 

 	 
}
  /* USER CODE END CAN_Task */

   
	



