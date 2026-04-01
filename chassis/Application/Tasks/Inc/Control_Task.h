/**
  ******************************************************************************
  * @file           : Control_Task.c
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


/**
 * @brief typedef structure that contains the information of chassis control
*/

typedef enum
{
CHASSIS_OFF,
CONTROL_GYR_CONTROL,
CONTROL_FOLLOW_CONTROL,
}Chassis_Mode;

//------------------------------------------------------------------------------
typedef struct    //底盘四个电机解算出的速度
{
	
 float V_LF;
 float V_RF;
 float V_LB;
 float V_RB;
	
 float Kx;        //底盘速度系数
 float Ky;
 float Kz;
	
}Chassia_Calculating_Send;

//--------------------------------------------------------------------------------
	
typedef struct   //小陀螺,跟随传输值
{
	    float Cos;
    	float Sin;
	    float Angle_Gap;
	    float Vx;
	    float Vy;
	    float test_angle;
	    float Yaw_Angle_380;
	    float Yaw_Angle_180_Difference_Value;
	    float Yaw_Angle_180_back_Difference_Value;
}Gyroscope;


//-----------------------------------------------------------------------------------

typedef struct 
{
	
	struct{
		
		float Chassis_LF_Velocity;
		float Chassis_RF_Velocity;
		float Chassis_LB_Velocity;
		float Chassis_RB_Velocity;
		
	
	}Target;	
 
 struct{
		
		float Chassis_LF_Velocity;
		float Chassis_RF_Velocity;
		float Chassis_LB_Velocity;
		float Chassis_RB_Velocity;
	 float YAW_Angle;
	
	}Measure;
	
	int16_t SendValue[4];
	Chassis_Mode  Control_Mode;
	
}Control_Info_Typedef;


extern Control_Info_Typedef Control_Info;
extern void Chassis_Calculating_speed(Chassia_Calculating_Send*sv);
extern Gyroscope gyr;

#endif //CONTROL_TASK_H
