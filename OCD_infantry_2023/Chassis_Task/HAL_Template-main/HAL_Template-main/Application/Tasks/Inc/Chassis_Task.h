#ifndef CHASSIS_TASK_H
#define CHASSIS_TASK_H

#include "motor.h"
#include "Comm_Task.h"


typedef enum 
{
Chassis,
Yaw_Position,
Yaw_Speed,
Yaw_Spin,
YAW_Position,
YAW_Speed,
YAW_Spin,
//比较奇怪  结合motor.h理解

}Chassis_Pid_Name;


typedef struct 
{
	
	 int Mode;
	 float Midangle;
	 float Angle_Gap;
	 struct 
	 {
				struct 
				{
				float Vx;
				float Vy;
				float Vw;
        		 }Raw;
		float 	Vx;
		float   Vy;
		float   Vw;
		float Vspin;
		float Course;
		float   V[4];
	 
	 }Move;
	 struct 
	 {
	    float 	 Cos;
    	float 	 Sin;
	 
	 }Transform;
	 int16_t 	 Output[4];
     uint8_t      TX[8];

}Chassis_Info_Typedef;

extern Chassis_Info_Typedef Chassis_Info;

#endif
