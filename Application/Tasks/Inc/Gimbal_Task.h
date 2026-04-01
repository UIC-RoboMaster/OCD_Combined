#ifndef GIMBAL_TASK_H
#define GIMBAL_TASK_H


#include "bsp_can.h"
#include "motor.h"



typedef enum 
{
Yaw_Angle,
Yaw_Speed,
Pitch_Angle,
Pitch_Speed,
Lock_Yaw_Angle,
Lock_Yaw_Speed,
Lock_Pitch_Angle,
Lock_Pitch_Speed,
	
Auto_Yaw_Angle,
Auto_Yaw_Speed,

Magnifier_Angle,
Magnifier_Speed,
GIMBAL_PID_NUM
}Gimbal_Pid_Name;

typedef enum 
{
OFF,
ON,
AUTO
}Gimbal_Mode_Name;

typedef enum 
{
CALIBRATION,
CLOSE,
OPEN,
}Magnifier_Mode_Name;


typedef struct 
{
     struct 
	{		float  Yaw_Angle;
		    float  Pitch_Angle;
			float  Luck_Yaw_Angle;
		    float  Luck_Pitch_Angle;
     }Target;
	struct 
	{
	int   State;
	int   Current;
	float Target;
	float Zero;
	float Close_Angle;
	float Open_Angle;
	}Magnifier;
	struct
	{
	float P[2];
	float Output[2];
	
	}Feedforward;

int8_t  Mode;
int8_t  Last_Mode;
int8_t Last_Mode_2;
//float Feedforward;
//float P_Feedforward;
int  Mode_Change;
int  Lock_Change;
	 struct 
	 {
		int Cycle;
		float Dead_Time;
		float Buffer_Time;
		bool State;
	 }Restart;
int16_t 	 Yaw_Output[4];
float        Pitch_Output[2];
uint8_t      Pitch_TX[8];
}Gimbal_Info_Typedef;



//float v;

//uint8_t *V1,*TX;

extern Gimbal_Info_Typedef Gimbal_Info; 



#endif 

