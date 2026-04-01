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
  LF_PID_Info,
  RF_PID_Info,
  LB_PID_Info,
  RB_PID_Info,
  Chassis_PID_Info_NUM,

}Chassis_PID_Info_Typedef;

typedef enum
{

  Gimbal_Yaw_Angle_PID_Info,
  Gimbal_Yaw_Velocity_PID_Info,
  Gimbal_PID_Info_NUM,

};

typedef enum 
{
  
  Chassis_LF=0,
  Chassis_RF=1,
  Chassis_LB=2,
  Chassis_RB=3,
  Chassis_PID_Param_NUM=4,

}Chassis_PID_Param_Typedef;

typedef enum
{
  Gimbal_Yaw_Angle=0,
  Gimbal_Yaw_Veloicity=1,
  Gimbal_PID_Param_NUM=2,

}Gimbal_PID_Param_Typedef;







typedef struct 
{
	
	struct{
		
		float Chassis_Velocity_LF;
		float Chassis_Velocity_RF;
		float Chassis_Velocity_LB;
		float Chassis_Velocity_RB;
	  float Vx;
    float Vy; 



	}Target;	
 
 struct{
		
	  float	Chassis_Velocity_LF;
		float Chassis_Velocity_RF;
		float Chassis_Velocity_LB;
		float Chassis_Velocity_RB;


	}Measure;
	 struct 
   {
    float Chassis_Velocity_LF; 
    float Chassis_Velocity_RF;
    float Chassis_Velocity_LB;
    float Chassis_Velocity_RB;
    float Gimbal_Yaw_Angle;
    float Gimbal_Yaw_Velocity;

   }Output;



  struct 
  { 
   
    int16_t Chassis_LF;
    int16_t Chassis_RF;
    int16_t Chassis_LB;
    int16_t Chassis_RB;



  }SendValue;
  
	
	
}Chassis_Info_Typedef;

extern Chassis_Info_Typedef Chassis_Info;


typedef struct 
{
  
  uint8_t Follow;//跟随  
	uint8_t Top;//陀螺
	uint8_t Working;//底盘失能/使能
	uint8_t SupercapWork; //开超电
	uint8_t FP_Work;//开飞坡
  

}Chassis_Mode_Typedef;
extern Chassis_Mode_Typedef Chassis_Mode;




typedef struct 
{
	uint8_t Flag;//数据标志
	uint8_t Last_Flag;//上一次数据
	

}Chassis_Data_State_Typedef;
extern Chassis_Data_State_Typedef Chassis_Data_State;



typedef struct
{
   float  Vx;
   float 	Vy;
   float 	Wz;
	 float  diff_angle;
	
}Gimbal_Coordinate_System_Typedef;


extern Gimbal_Coordinate_System_Typedef Gimbal_Coordinate_System;





#endif //CONTROL_TASK_H




