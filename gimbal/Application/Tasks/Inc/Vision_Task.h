/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : Vision_Task.h
  * @brief          : Vision task
  * @author         : Yan Yuanbin
  * @date           : 2023/05/21
  * @version        : v1.0
  ******************************************************************************
  * @attention      : None
  ******************************************************************************
  */
/* USER CODE END Header */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef VISION_TASK_H
#define VISION_TASK_H

/* Includes ------------------------------------------------------------------*/
#include "config.h"
/* Exported types ------------------------------------------------------------*/
/**
 * @brief typedef structure that contains the information for the Vision.
 */
typedef struct
{
	
	uint8_t MiniPC_SendBuf[16];
	uint8_t MiniPC_ReceiveBuf[16];
	
	
	struct{
	
	 uint8_t	Distance[4];
	 uint8_t	Yaw[4];
   uint8_t  Pitch[4];
	
	}Int;
	

	float Distance;
	float armor;
	
  bool IF_Aiming_Enable;  /*!< vision aiming enable flag */

  bool IF_Fire_Accept;    /*!< fire acception */

  float Target_Pitch;   /*!< target pitch angle in radians */
  float Target_Yaw; 	/*!< target yaw angle in radians */
	
}Vision_Info_Typedef;

/* Exported variables --------------------------------------------------------*/
extern Vision_Info_Typedef Vision_Info;

extern void Vision_Receive_Info(Vision_Info_Typedef *Vision_Info,uint8_t* Buf, const uint32_t *Len);
/* Exported functions prototypes --------------------------------------------*/

#endif
