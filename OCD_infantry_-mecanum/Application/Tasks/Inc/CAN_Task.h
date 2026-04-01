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

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef CAN_TASK_H
#define CAN_TASK_H

/* Includes ------------------------------------------------------------------*/
#include "stdint.h"
#include "stdbool.h"
typedef  struct{
	    uint8_t   DischargeATK;
	    uint8_t SuperCapSwitch;
	    uint8_t Cap_Percent;
      uint16_t Chassis_Power;
	    uint8_t Cap_Mode;
	    float Cap_V;
	    float IN_C;
	    uint8_t P_Set_Send;//??????
      uint8_t rbuff[4];
      int16_t rxbuff[2];
	   uint8_t Enable_flag;
}SuperCap_Info_t;
typedef struct
{
	struct{
		uint16_t Shooter_17mm_1_Barrel_Heat;
		float Shoot_Initial_Speed;
		uint8_t Shooter_Barrel_Cooling_Value;
		uint16_t Shooter_Barrel_Heat_limit;
		bool Heat_Update_Flag;
	}Refree;	
	struct
	{
	
	}Shoot;
	uint8_t key_v;
	uint8_t Shoot_Mode;
}Comm_Info_t;
extern SuperCap_Info_t SuperCap_Info;
extern Comm_Info_t Comm_Info;

#endif //CAN_TASK_H
