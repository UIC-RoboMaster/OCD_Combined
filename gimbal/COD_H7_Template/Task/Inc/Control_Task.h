#ifndef CONTROL_TASK_H
#define CONTROL_TASK_H
#include "cmsis_os.h"
typedef enum
{

Normal,
Auto_aim_pitch,

}MODE_num;


typedef struct{
	
	
struct{
float target[2];
int16_t output[2];
float speed;
uint8_t speed_int[4];
float shoot_speed_ff[2];
float speed_target;
float speed_last;
float Fire_Speed_Offset;
	
int16_t max_time;	
	
}shoot;



struct{

float target;
int16_t output;

}pitch;



struct{
float target;



}trigger;
	
struct{

int symbol;


}mode;



}gimbal_Info_Typedef;
	
	
extern gimbal_Info_Typedef gimbal;



#endif