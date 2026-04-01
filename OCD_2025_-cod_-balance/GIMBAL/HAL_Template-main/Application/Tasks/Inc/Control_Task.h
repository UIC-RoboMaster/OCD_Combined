#ifndef CONTROL_TASK_H
#define CONTROL_TASK_H
#include "cmsis_os.h"
#include "stdbool.h"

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
	SHOOT_REMOTE,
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
		float Tigger_Speed;	
		float Tigger_Angle;
			
		}Target;
	
	
	}Shoot;

  float Yaw_Output;
	float Pitch_Output;

	float	Yaw_Err;
 uint16_t SendValue[5];
	uint8_t Control_Mode;
 uint8_t Shoot_Mode;
uint8_t Gimbal_Mode;
}Gimbal_Info_Typetef;


extern Gimbal_Info_Typetef Gimbal_Info;

#endif



