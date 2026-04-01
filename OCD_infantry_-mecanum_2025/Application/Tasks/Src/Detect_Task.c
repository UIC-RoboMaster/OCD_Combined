/* USER CODE BEGIN Header */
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

/* USER CODE BEGIN Header_Detect_Task */
/**
* @brief Function implementing the StartDetectTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_Detect_Task */

void Detect_Task(void const * argument)
{
  /* USER CODE BEGIN Detect_Task */
 TickType_t Detec_Task_SysTick = 0;
 
  /* Infinite loop */
  for(;;)
  {
    Detec_Task_SysTick = osKernelSysTick();
		
		
       osDelay(1);
   }


  /* USER CODE END Detect_Task */
}


