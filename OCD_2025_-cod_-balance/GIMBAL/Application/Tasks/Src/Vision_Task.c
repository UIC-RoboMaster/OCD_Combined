/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : Vision_Task.c
  * @brief          : Vision task
  * @author         : Yan Yuanbin
  * @date           : 2023/07/23
  * @version        : v2.1
  ******************************************************************************
  * @attention      : None
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "cmsis_os.h"
#include "Vision_Task.h"
#include "INS_Task.h"
#include "api_trajectory.h"
#include "usbd_cdc_if.h"
#include "Control_Task.h"
/* Private variables -----------------------------------------------------------*/

static void Vision_Send_Info(Vision_Info_Typedef *Vision_Info);
/**
 * @brief structure that contains the information for the Vision.
 */
Vision_Info_Typedef Vision_Info;
/* USER CODE BEGIN Header_Vision_Task */
/**
* @brief Function implementing the StartVisionTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_Vision_Task */
void Vision_Task(void const * argument)
{
  /* USER CODE BEGIN Vision_Task */
  TickType_t Vision_Task_SysTick = 0;

  /* Infinite loop */
  for(;;)
  {
    Vision_Task_SysTick = osKernelSysTick();


    Vision_Send_Info(&Vision_Info);

    osDelayUntil(&Vision_Task_SysTick,1);
  }
  /* USER CODE END Vision_Task */
}
//------------------------------------------------------------------------------

static void Vision_Send_Info(Vision_Info_Typedef *Vision_Info){

  uint8_t *Yaw_Pointer, *Pitch_Pointer , *Roll_Pointer;
  
	Yaw_Pointer   = (uint8_t *)&INS_Info.Yaw_Angle;
  Pitch_Pointer = (uint8_t *)&INS_Info.Pitch_Angle;
	Roll_Pointer  = (uint8_t *)&INS_Info.Roll_Angle;
	

	Vision_Info->MiniPC_SendBuf[0] = 0xFF;
	
	if(Gimbal_Info.Robot_Color == 0){ //À¶
	
		if(Gimbal_Info.Small_Buff_Flag == 1){
		
	Vision_Info->MiniPC_SendBuf[1] = 3;
		
		}else if(Gimbal_Info.Big_Buff_Flag ==1){
		
	Vision_Info->MiniPC_SendBuf[1] = 5;			
		
		}else 	Vision_Info->MiniPC_SendBuf[1] = 0;
	
	}else if(Gimbal_Info.Robot_Color == 1){//ºì
		
		if(Gimbal_Info.Small_Buff_Flag == 1){
		
	Vision_Info->MiniPC_SendBuf[1] = 2;
		
		}else if(Gimbal_Info.Big_Buff_Flag ==1){
		
	Vision_Info->MiniPC_SendBuf[1] = 4;			
		
		}else 	Vision_Info->MiniPC_SendBuf[1] = 1;
		
	}
		
	//Vision_Info->MiniPC_SendBuf[1] = 3;
		
	Vision_Info->MiniPC_SendBuf[2] = * Roll_Pointer;
	Vision_Info->MiniPC_SendBuf[3] = *(Roll_Pointer + 1);
	Vision_Info->MiniPC_SendBuf[4] = *(Roll_Pointer + 2);
	Vision_Info->MiniPC_SendBuf[5] = *(Roll_Pointer + 3);
	Vision_Info->MiniPC_SendBuf[6] = * Pitch_Pointer;
	Vision_Info->MiniPC_SendBuf[7] = *(Pitch_Pointer  + 1);
	Vision_Info->MiniPC_SendBuf[8] = *(Pitch_Pointer  + 2);
	Vision_Info->MiniPC_SendBuf[9] = *(Pitch_Pointer  + 3);
	Vision_Info->MiniPC_SendBuf[10] = * Yaw_Pointer;
	Vision_Info->MiniPC_SendBuf[11] = *(Yaw_Pointer  + 1);
  Vision_Info->MiniPC_SendBuf[12] = *(Yaw_Pointer  + 2);
  Vision_Info->MiniPC_SendBuf[13] = *(Yaw_Pointer  + 3);
  Vision_Info->MiniPC_SendBuf[14] = Gimbal_Info.Shoot.Bullet_Speed;
  Vision_Info->MiniPC_SendBuf[15] = 0;
  Vision_Info->MiniPC_SendBuf[16] = 0;
  Vision_Info->MiniPC_SendBuf[17] = 0;
  Vision_Info->MiniPC_SendBuf[18] = Gimbal_Info.Vision_Flag;
  Vision_Info->MiniPC_SendBuf[19] = 0;
  Vision_Info->MiniPC_SendBuf[20] = 0x0D;
	CDC_Transmit_FS(Vision_Info->MiniPC_SendBuf,21);

}

float bit8TOfloat32(uint8_t change_info[4])
{
	union
	{
    float float32;
		uint8_t  byte[4];
	}u32val;

  u32val.byte[0] = change_info[0];
  u32val.byte[1] = change_info[1];
  u32val.byte[2] = change_info[2];
  u32val.byte[3] = change_info[3];

	return u32val.float32;
}

void Vision_Receive_Info(Vision_Info_Typedef *Vision_Info,uint8_t* Buf, const uint32_t *Len){


	Vision_Info->IF_Fire_Accept = Buf[1];
	
	Vision_Info->Int.Pitch[0] = Buf[2];
	Vision_Info->Int.Pitch[1] = Buf[3];
	Vision_Info->Int.Pitch[2] = Buf[4];
	Vision_Info->Int.Pitch[3] = Buf[5];

	Vision_Info->Int.Yaw[0] = Buf[6];
	Vision_Info->Int.Yaw[1] = Buf[7];
  Vision_Info->Int.Yaw[2] = Buf[8];
	Vision_Info->Int.Yaw[3] = Buf[9];
	
  Vision_Info->Int.Distance[0] = Buf[10];
	Vision_Info->Int.Distance[1] = Buf[11];
  Vision_Info->Int.Distance[2] = Buf[12];
	Vision_Info->Int.Distance[3] = Buf[13];
	
	Vision_Info->Distance = bit8TOfloat32(Vision_Info->Int.Distance);
	Vision_Info->Target_Pitch = bit8TOfloat32(Vision_Info->Int.Pitch);
	Vision_Info->Target_Yaw = bit8TOfloat32(Vision_Info->Int.Yaw);
	

}