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
#include "System_Task.h"
#include "Gimbal_Task.h"
#include "bsp_dwt.h"

int GetTick;float  tim;
/* Private variables -----------------------------------------------------------*/
/**
 * @brief structure that contains the information for the solved trajectory.
 */
SolveTrajectory_Typedef SolveTrajectory={
  .Camera_Yaw_Vertical = 0.f,
  .Camera_Yaw_Horizontal = 0.f,
  .Time_Offset = 0.75f,
	.Armor_Yaw_Limit = 0.7f,
	.Armor_Yaw_Limit_Offset = 0.f,
//	.Bias_Yaw=0.f,
//	.Bias_Pitch=-0.4,

};

int GetTick;
float  Vision_tim;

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
//  TickType_t systick = 0;
  TickType_t systick = 0;
//MiniPC_SendPacket.detect_color=1;//Comm_Info.Gimbal.Enemy_Color;

	Vision_Info.Bias_Yaw=1.2f;
	Vision_Info.Bias_Pitch=-0.4f;
	Vision_Info.Bollet_Speed=15.2f;
//	MiniPC_SendPacket.Bias_Yaw=1;
//	MiniPC_SendPacket.Bias_Pitch=0.1;
    systick = osKernelSysTick();
	
	MiniPC_SendPacket.detect_color=0;	// .detect_color=1, //0ºì  1À¶


  /* Infinite loop */
  for(;;)
  {
	  

//    systick = osKernelSysTick();

    /* received minipc tracking , Enable the vision aiming */
    Vision_Info.IF_Aiming_Enable = (MiniPC_ReceivePacket.tracking == true);

    /* update the transmit euler angle in radians */
    MiniPC_SendPacket.pitch = -INS_Info.angle[IMU_ANGLE_INDEX_ROLL]+Vision_Info.Bias_Pitch*DegreesToRadians;
    MiniPC_SendPacket.yaw   = INS_Info.angle[IMU_ANGLE_INDEX_YAW]+Vision_Info.Bias_Yaw*DegreesToRadians;
    MiniPC_SendPacket.roll  = INS_Info.angle[IMU_ANGLE_INDEX_PITCH];

    /* update the solve trajectory */
		SolveTrajectory_Update(&SolveTrajectory,-MiniPC_SendPacket.pitch,MiniPC_SendPacket.yaw,Vision_Info.Bollet_Speed);

    /* transform the solved trajetory */
    SolveTrajectory_Transform(&MiniPC_SendPacket,&MiniPC_ReceivePacket,&SolveTrajectory);

    Vision_Info.target_Pitch = SolveTrajectory.armorlock_pitch * RadiansToDegrees;//+SolveTrajectory.Bias_Pitch;
    Vision_Info.target_Yaw = SolveTrajectory.armorlock_yaw * RadiansToDegrees;//+SolveTrajectory.Bias_Yaw;
		
		/* update the fire control flag */
		Vision_Info.IF_Fire_Accept = (SolveTrajectory.control_status == 2 && Vision_Info.IF_Aiming_Enable == true);


		Vision_Info.Now_Mode=Gimbal_Info.Mode;

//		if((Vision_Info.Now_Mode!=AUTO)&&((systick%100==0)||(systick%100==1)))
//			MiniPC_SendPacket.reset_tracker=1;
//		else
//			MiniPC_SendPacket.reset_tracker=0;

    /* transmit the minipc frame data */
    MiniPC_SendFrameInfo(&MiniPC_SendPacket);
		tim=1000.f/(HAL_GetTick()-GetTick);
		GetTick=HAL_GetTick();
    /* update the task DWT timeline */
    SolveTrajectory.Task_DWT_Timeline = DWT_GetTimeline_s();

    osDelayUntil(&systick,2);
  }
  /* USER CODE END Vision_Task */
}
//------------------------------------------------------------------------------

