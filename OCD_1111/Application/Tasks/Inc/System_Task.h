#ifndef SYSTEM_TASK_H
#define SYSTEM_TASK_H

#include "bsp_can.h"
#include "remote_control.h"
#include "motor.h"



typedef struct
{
uint8_t TX[8];

}
CanTX_Info_Typedef;






typedef enum
	
{
	Disable,//Ê§ÄÜ
	Follow,//¸úËæ
	Spin,//Ð¡ÍÓÂÝ
	Lock,//Ëø¶¨
	
}Comm_Mode_Name;

	typedef struct 
	{
	char  KeyBoard_Trigger;	
		
	struct{
		int16_t Pitch_Angle;
		uint8_t Shoot_Speed_Reset;
		char  Mode;
		char  power;
		//char Mode_2;
		bool  Mode_Change;
		bool Fire_Open;
		struct {
				uint32_t StdId;
				float Vy;
				float Vx;
				}Move;
		int16_t Output[4];
			}Chassis;
	
	struct{
			uint32_t StdId;
			int16_t Input[4];
			float Feedforward;
			uint8_t  survive;
			uint8_t Enemy_Color;
			uint8_t Heat;
			}Gimbal;

	}Comm_Iifo_Typedef;
			
extern Comm_Iifo_Typedef Comm_Info;

	
	
	
//uint32_t serial_test;





#endif
