#include "Power_Control.h"
#include "motor.h"
#include "bsp_can.h"
#include "stdio.h"
#include "math.h"


double tset23;
double tset_b;
double tset_c;
double tset_temp;
double tset123;

int16_t test_p_c[10];

void Power_Calucate( DJI_Motor_Info_Typedef *Chassis_Motor, PID_Info_TypeDef *Chassmis_Pid)
{
	uint8_t i=0;
	double power_scale=0;
	//uint16_t max_power_limit = 10;
	float chassis_max_power = 10;
	float input_power = 0;		
	float initial_give_power[1];
	float initial_total_power = 1;
	float scaled_give_power[1];

	float K1 = 1.23e-07;
	float K2 = 1.453e-07;
	float a = 4.8809998f;
float toque_coefficient = 1.99688994e-6f; // 
	double temp ;
	for ( i = 0; i < 4; i++)
	{
		initial_give_power[i] = (float)Chassis_Motor[i].Data.velocity * toque_coefficient * +Chassmis_Pid[i].Output +
								K2 * (float)Chassis_Motor[i].Data.velocity * (float)Chassis_Motor[i].Data.velocity +
								K1 * Chassmis_Pid[i].Output * Chassmis_Pid[i].Output + a;

		

		if (initial_give_power < 0)
			continue;
		initial_total_power += initial_give_power[i];
		
		test_p_c[5]=initial_total_power;
		
	}

	if (initial_total_power > chassis_max_power)
	{

		 power_scale = chassis_max_power /initial_total_power;
		
		
       tset23=power_scale;
		
		for ( i = 0; i <4; i++)
		{
			
			scaled_give_power[i] =(initial_give_power[i] * power_scale);
			
			
       tset123=	scaled_give_power[i];
			
			if (scaled_give_power[i] < 0)
			{
				continue;
			}
			float b = toque_coefficient * (float)Chassis_Motor[i].Data.velocity;
			
      tset_b=b;
			
			float c = K2 * (float)Chassis_Motor[i].Data.velocity * (float)Chassis_Motor[i].Data.velocity - scaled_give_power[i] + a;
			
         tset_c=c;
			
			if (Chassmis_Pid[i].Output > 0)
			{
				 temp = (-b + sqrt(b * b - 4 * K1 * c)) / (2 * K1);
				
           tset_temp=temp;
				
				if (temp > 16000)
				{
					Chassmis_Pid[i].Output = 16000;
				}
				else

					Chassmis_Pid[i].Output = temp;
			}

			else
			{
				temp = (-b - sqrt(b * b - 4 * K1 * c)) / (2 * K1);

				if (temp < -16000)
				{
					Chassmis_Pid[i].Output = -16000;
				}
				else

					Chassmis_Pid[i].Output = temp;
			}
		}
	}

}
