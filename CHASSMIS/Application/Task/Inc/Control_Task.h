#ifndef CONTROL_TASK_H
#define CONTROL_TASK_H
#include "stdint.h"
#include "stdbool.h"
#include "arm_math.h"

#define Hub_Diameter 0.055f
#define Motor_Reduction_Ratio 15.098f
#define DJ3508_Reduction_Ratio 3591/187
#define T_Coefficient 4669.44	
#define Turn_T_Coefficient 100


typedef enum{
	
	CHASSMIS_WEAK,
	CHASSIS_BALANCE,
	CHASSMIS_JUMP,
	CHASSMIS_SPIN,
	CHASSMIS_SPIN_OFF,
  CHASSMIS_STOOL ,
	CHASSMIS_STOOL_OFF,
	CHASSIS_MODE_NUM,
	

}Chassis_Mode_e;

typedef enum{

	CHASSMIS_LEG_LOW,
	CHASSMIS_LEG_HIGH,


}Chassmis_Leg_e;

typedef enum{

	Remote_Control_Mode,
	Key_Board_Mode,
	Control_OFF,

}Control_Mode_e;

typedef enum{
GIMBAL_WEAK,
	GIMBAL_ON,
	

}Gimbal_Mode_e;


typedef struct{

	float LQR_K[2][6];
  float LQR_X[6];
  float LQR_Output[2][6];
	
  struct
  {
	float L1,L2,L3,L4,L5;
  float L0,L0_dot,Last_L0,Target_L0,Target_L0_L;
	float Phi1,Phi4;
	float  Phi2,Phi3,Phi0,Last_Phi0,Phi1_dot,Phi4_dot,X_C_dot,Y_C_dot;
	float sqrt_A2_B2_C2;
	float Phi0_dot;
	float X_B,Y_B,X_D,Y_D,X_C,Y_C;
	float A0,B0,C0,LBD_2,LBD;;
			float X_D_X_B,Y_D_Y_B;
			float Sqrt_Cache;
  }VMC;
		

	struct{
		float Phi;
		float Phi_dot;
		float Last_Phi;
    float Chassis_Position;
    float Chassis_Velocity;
	
		float Theta;
    float Last_Theta;
    float Theta_dot;
    float Last_Theta_dot;
		
		float Tp;
		float F;
	
	}Measure;

	struct{
	
		float Phi;
		float Phi_dot;
		float Last_Phi;
    float Chassis_Position;
    float Chassis_Velocity;
	
		float Theta;
    float Last_Theta;
    float Theta_dot;
    float Last_Theta_dot;
	
	}Target;
	
	struct
	{	
		float Stand_T;
		float Balance_Tp;
		 float T;
		float Tp;
		float F;
		float Turn_T;
		float Leg_Coordinate_Tp;
	  float	Leg_Length_F;
		float Roll_F;
		float Spin_T;
	}Moment;
	
	struct{
		
	  
    float FN;
		float P;
		uint8_t Flag;
		
	}Support;
	
	struct{
		
	float T1;
	float T2;
		
	}SendValue;
	
	float W_Velocity;
	float W_wheel;
	float	Predict_Velocity;
  float	Fusion_Velocity;
	float Phi0_3,Phi1_2,Phi3_2,Phi0_2,Phi3_4;
	float Gravity_Compensation;
	
	
}Leg_Info_typedef;



typedef struct{

Leg_Info_typedef L_Leg_Info;
Leg_Info_typedef R_Leg_Info;
	

	struct {
	
		struct{
	uint16_t	Balance_Number_Cnt;
	bool IF_Balance_Init;
		
		}Balance_Init;
		
		bool Bagin_Init;
		bool IF_Joint_Init;
		
		struct{
 uint8_t Joint_Reduction_Flag[4];
		
		}Joint_Init;
		
		struct{
		bool IF_Velocity_Init;
		uint16_t Velocity_Cnt;
	 }Velocity_Init;	
		
	 struct{
		bool IF_Yaw_Init;
		uint16_t Yaw_Right_Cnt;
		}Yaw_Init;
	 
	}Init;
	
	struct{
	  
		bool Climb_Complete;
		bool Jump_Flag;
		bool Jump_Flag1;
		bool Jump_Flag2;
		bool Jump_Flag3;
		bool Jump_Flag4;
    uint32_t Cnt1;
		uint32_t Cnt2;
		uint32_t Cnt3;
		uint32_t Cnt4;
	bool Jump_Change;
	bool 	Jump_Last_Change;
	bool Jump_Last2_Change;	
		bool Low_Flag;
		
		
	}Jump;
	
	struct{
	
	bool Begin_Climb_Flag;
	bool	Climb_Flag;
	bool	Climb_Complete_Flag;
	uint16_t	Cnt;
	
	}Climb;
	
	
	struct{
	
		uint16_t Cnt;
		bool Flag;
	
	
	}Fall;
	
	struct{

	float Target_Speed;
	float T;
	float t;
	uint16_t cnt;	
  float Err_t;	
		float Target_Spin_Velocity_MAX;
	}Spin;
	
	
	struct{
	
	float Target_V;
	int16_t Output[2];
		float Spin_Target_V;
	float Spin_Speed;
	float	Target_Spin_Velocity_MAX;
	}Small_Stool;
	

	struct{
	
	
   float	Tigger_Speed;
		bool Lock_Flag;
		uint16_t Cnt1;
		uint16_t Cnt2;
		float Heat_FLAG;
		bool Vision_IF_Fire;
		bool Gimbal_Mode;
		uint8_t Vision_IF_Fire_Enable;
		float Angle;
		struct{
		
		uint16_t Heat_Ctrl_Err;
		uint16_t Shoot_Time;
		uint16_t	Last_Shoot_time;
		uint16_t	Shoot_Count;
		float BulletFeed;	
		float Tigger_Speed;
		}Heat;
		
	}Tigger;
	
	struct {
	
		float cos;
		float sin;
	  float K;
	
	}Slope;
	
  float Target_Yaw;
  float Yaw_Err;
	float Yaw_Err_Spin;
  uint8_t Chassmis_Mode;
  uint8_t Gimbal_Mode;
  uint8_t Control_Mode;
	uint8_t Control_State;
	uint8_t Control_Spin;
	uint8_t Control_Stool;
	bool Jump_Flag;
	bool Control_Spin_Flag;
	bool Control_Stool_Flag;
	bool SuperPower_Flag;
	bool Drill_hole_Flag;
	uint8_t Leg_Length_Mode;
  float K_Turn;
	float K_Stand;
  float	Chassis_Velocity;
  float Chassis_Possion;	
  float Chassis_Accel;
  float Target_Velocity	;
  float Target_A_D_Velocity	;	
	float Target_Spin_Velocity	;
	float Target_Velocity_MAX;
	float Target_Stool_Velocity_MAX;
	float Growth_Factor;
	float Jump_Constant_Velocity;
	bool Jump_Constant_Velocity_Flag;
	float buffer_energy;
	uint8_t Last1_Wheel_Hug_Motor_L_Currunt;
	uint8_t Last2_Wheel_Hug_Motor_L_Currunt;
	uint8_t Last1_Wheel_Hug_Motor_R_Currunt;
	uint8_t Last2_Wheel_Hug_Motor_R_Currunt;
	uint8_t L_Currunt_err;
	uint8_t R_Currunt_err;
  float	Accel;	
  float DM_Possion;
  bool Robot_Color;
  bool Shoot_Flag;
	float Tigger_Output[1];
	bool Small_Buff_Flag;
	bool Big_Buff_Flag;
	bool Buff_Flag;
	bool Single_Flag;
	

	
}Control_Info_typedef;


typedef struct{

  float Chassmis_Power;
	float Manage_Power;
float Chassmis_Power_Sum;
	float Power_20000J_Sum;
float Power_20000J_Sum_Percent;
	float Klimit;
	float Plimit;
	float Power;
	uint16_t Power_Buffer;
	uint16_t Power_Max;
	float VIC_T_Output[2];
 float Turn_T_Output[2];
  uint8_t Percent_Cap;
}Power_Info_Typedef;


extern Power_Info_Typedef Power_Info;
 
extern Control_Info_typedef Control_Info;








#endif