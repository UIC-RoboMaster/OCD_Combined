#ifndef SHOOT_TASK_H
#define SHOOT_TASK_H

#include "INS_Task.h"
#include "bsp_can.h"
#include "motor.h"

typedef enum
{
    Shoot,
    TOGGLE_Angle,
    TOGGLE_Speed,
	Toggle_Angle=2,
	Toggle_Speed
	
}Shoot_PID_Name;


typedef struct{


struct
{
int State;//Reload;
float Angle;

float Time;
//int32_t /*Time,*/Stuck_Time;
}Fire;

float Speed;
uint8_t Speed_mode,TX[8];
int16_t Mode,Output[4];


}Shoot_Info_Typedef;

 
extern  Shoot_Info_Typedef Shoot_Info ;




#endif //
