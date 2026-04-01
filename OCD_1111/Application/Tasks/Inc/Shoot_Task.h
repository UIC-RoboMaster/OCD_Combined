#ifndef SHOOT_TASK_H
#define SHOOT_TASK_H

#include "INS_Task.h"
#include "bsp_can.h"
#include "motor.h"

typedef enum
{
    Shoot,
//    Shoot2,
//    Shoot3,
//	Shoot4,
//	Shoot5,
//	Shoot6,
    Toggle_Angle,
    Toggle_Speed,

}Shoot_PID_Name;

typedef enum
{   
	Fire_OFF,
    Fire_STANDBY,
	Fire_ON
}Shoot_State_Name;




typedef struct
{


struct
{
int State,Reload;
float Angle;

float Time;
int Trigger;
int Auto_Reset;
int Change_Speed;
//int Overlock;
	struct
	{
	int State;
	float Trigger_Time;
	float Time_Start; 
	}Oveerlock;
	struct 
	{
	int State;
	float Time;
	
	}Struck;
	
	
//bool Change;
bool Reset;
}Fire;

float Speed;
uint8_t Speed_mode,TX[8];
int16_t Mode,Output[4];


}Shoot_Info_Typedef;

 
extern  Shoot_Info_Typedef Shoot_Info ;

extern float Shoot_Speed[11];


#endif //
