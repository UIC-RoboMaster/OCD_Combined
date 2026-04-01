/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : Detect_Task.c
  * @brief          : Detect task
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
#include "Detect_Task.h"
#include "Control_Task.h"
#include "remote_control.h"
#include "bsp_tim.h"
#include "bsp_gpio.h"
#include "bsp_ADC.h"
#include "bsp_buzzer.h"
/**
  * @note turn on:  800
	*       turn off: 4150
	*/

/* USER CODE BEGIN Header_Detect_Task */
/**
* @brief Function implementing the StartDetectTask thread.
* @param argument: Not used
* @retval None
*/

bool Board_Communication;
bool Low_Voltage;


static void Board_Communication_Detection(Remote_Info_Typedef *remote_ctrl);
/* USER CODE END Header_Detect_Task */
void Detect_Task(void const * argument)
{
  /* USER CODE BEGIN Detect_Task */
//  TickType_t systick = 0;
  initVoltageMonitor(&voltage_monitor, 20.0f, 19.0f);
  /* Infinite loop */
  for(;;)
  {
    Remote_Message_Moniter(&remote_ctrl);

    updateMusicPlayer(&music_player);

    updateVoltageMonitor(&voltage_monitor);
		
		Board_Communication_Detection(&remote_ctrl);
		
     if(getVoltageStatus(&voltage_monitor) != VOLTAGE_NORMAL)
		 {
		   if(Low_Voltage == 0)
			 {
				 
		   ItsMyGo();	
			 Low_Voltage = 1;				 
				 
			 }
		 }

    osDelay(1);
  }
  /* USER CODE END Detect_Task */
}

static void Board_Communication_Detection(Remote_Info_Typedef *remote_ctrl)    //Ò£¿ØÆ÷¶ªÊ§¼ì²â
{
   if(remote_ctrl->rc.s[0] == 0 || remote_ctrl->rc.s[1] == 0)
	 {
	   if(Board_Communication == 0)
		 {
		 ItsMyGo();
		 Board_Communication = 1;
			 
		 }
 
	 }
	 if(remote_ctrl->rc.s[0] > 0 || remote_ctrl->rc.s[1] > 0)
	 {
	  Board_Communication = 0;
		 
	 }

}
