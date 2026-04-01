#ifndef POWER_CONTROL_H
#define POWER_CONTROL_H

#include "stdint.h"
#include "motor.h"


//typedef  struct{
//	 
//	int16_t I_Current[4];
//	float I_Torgue[4];
//	float P_m[4];
//	float Torgue[4];
//  float P_in;
//	float K1,K2;
//	float a;
//  float toque_coefficient; 
//	float measuer_power;
//	float	temp;
//	float power_scale;
//	
//	
//}Power_Control_Info_Typedef;

//extern Power_Control_Info_Typedef  Power_Control_Info;
extern void Power_Calucate( DJI_Motor_Info_Typedef *Chassis_Motor, PID_Info_TypeDef *Chassmis_Pid);
#endif

