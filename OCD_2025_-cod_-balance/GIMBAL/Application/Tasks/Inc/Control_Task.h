/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : Control_Task.h
  * @brief          : Control task
  * @author         : Yan Yuanbin
  * @date           : 2023/04/27
  * @version        : v1.0
  ******************************************************************************
  * @attention      : None
  ******************************************************************************
  */
/* USER CODE END Header */


/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef CONTROL_TASK_H
#define CONTROL_TASK_H

/* Includes ------------------------------------------------------------------*/
#include "stdint.h"
#include "stdbool.h"

/* Exported defines -----------------------------------------------------------*/
#define SHOOT_SPEED_15M_S    4600
#define SHOOT_SPEED_18M_S    5100
#define SHOOT_SPEED_30M_S    7250
#define TRIGGER_FREQ_1_HZ     450
#define TRIGGER_FREQ_2_HZ     750
#define TRIGGER_FREQ_3_HZ     1000
#define TRIGGER_FREQ_4_HZ     1250
#define TRIGGER_FREQ_5_HZ     1500
#define TRIGGER_FREQ_6_HZ     1750
#define TRIGGER_FREQ_7_HZ     2000
#define TRIGGER_FREQ_8_HZ     2400
#define TRIGGER_FREQ_9_HZ     2700
#define TRIGGER_FREQ_10_HZ    3000
#define TRIGGER_FREQ_12_HZ    3600
#define TRIGGER_FREQ_14_HZ    4200
#define TRIGGER_FREQ_16_HZ    4800
#define SignBit(x)  ((x) > 0 ? 1 : ((x) < 0 ? -1 : 0))

/* Exported types ------------------------------------------------------------*/
/**
 * @brief typedef enum that contains the Shooter Mode.
 */


	typedef enum{
		
	Gimbal_WEAK,

	Gimbal_Vision,	
	Gimbal_Enable,
		
	Gimbal_MODE_NUM,
	

}Gimbal_Mode_e;

typedef enum{

	 Gimbal_Remote,
	Gimbal_KeyBoard,

}Control_Mode;


typedef enum{

	SHOOT_WEAK,
	SHOOT_Enable,
	SHOOT_VISION,
	
	
	Shoot_MODE_NUM,

}Shoot_Mode_e;


typedef struct
{
	
  struct{
	
		float  Yaw_Angle;
		float  Pitch_Angle;
   float Last_Yaw_Angle;
		float Last_Pitch_Angle;
	float Last2_Yaw_Angle;
		float Last2_Pitch_Angle;
}Target;

struct{

	  float  Yaw_Angle;
		float  Pitch_Angle;

}Measure;

	struct{
		uint8_t Yaw_int[4];
	  uint8_t Pitch_int[4];
	 uint8_t Distance_int[4];
		bool Flag;
		float Target_Yaw;
		float Target_Pitch;
	float Distance;
	
	}Vision;

	struct{
			
		struct{
		
	int16_t	ShootSpeed;

			
		}Target;
	float Fire_Speed_Offset;
	float Bullet_Speed;	
	float Last_Bullet_Speed;
	
	}Shoot;

  float Yaw_Output;
	float Pitch_Output;

	float	Yaw_Err;
 uint16_t SendValue[5];
	uint8_t Control_Mode;
 uint8_t Shoot_Mode;
uint8_t Gimbal_Mode;
	uint8_t robot_level;
	uint8_t Chassmsi_Init_Yaw[4];
	float Chassmsi_Yaw;
	bool Vision_Flag;
	bool Robot_Color;
	bool Shoot_Flag;
	bool Small_Buff_Flag;
	bool Big_Buff_Flag;
	bool Gimbal_OutPut;
  float Err;
}Gimbal_Info_Typetef;


extern Gimbal_Info_Typetef Gimbal_Info;







#endif // CONTROL_TASK_H
