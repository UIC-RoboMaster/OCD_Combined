#ifndef GIMBAL_TASK_H
#define GIMBAL_TASK_H


#include "bsp_can.h"
#include "motor.h"



typedef enum 
{
YAW_Angle,
YAW_Speed,
PITCH_Angle,
PITCH_Speed,
GIMBAL_PID_NUM
}Gimbal_Pid_Name;



typedef struct 
{
     struct 
     {float Yaw_Angle;
	 float  Pitch_Angle;
     }Target;
//		 struct 
//			 {
//				 float Max;
//				 float Min;
//			 }Limit;
int Mode;
int16_t 	 Output[4];
uint8_t      TX[8];
}Gimbal_Info_Typedef;


extern Gimbal_Info_Typedef Gimbal_Info; 



#endif 

