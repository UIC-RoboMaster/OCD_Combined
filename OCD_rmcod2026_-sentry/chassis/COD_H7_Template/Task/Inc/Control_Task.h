/**
  ******************************************************************************
  * @file           : Control_Task.c
  * @brief          : Control task
  * @author         : Yan Yuanbin
  * @date           : 2023/04/27
  * @version        : v1.0
  ******************************************************************************
  * @attention      : None
  ******************************************************************************
  */
/* USER CODE END Header */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef CONTROL_TASK_H
#define CONTROL_TASK_H

/* Includes ------------------------------------------------------------------*/
#include "stdint.h"
#include "stdbool.h"


/**
 * @brief typedef structure that contains the information of chassis control
*/

typedef enum
{
	Follow,
	Chassis_Off,
  Off,
  Shoot,
	Vision,
	Chassis_Auto,
  Auto,
  Spin,
	Spin_Vision,
} Control_Mode_Typedef;


typedef struct 
{
	struct{
		
	  float	Chassis_Velocity[4];
		float Chassis_Angle[4];
    float Vision_Yaw_Angle;
	
		int16_t Vx;
    int16_t Vy;
	 float Shoot_Speed;
	
	}Target;	
	
	
 struct{
	  float	Chassis_Velocity[4];
		float Chassis_Angle[4];
	 float	Chassis_Angle_v[4];
	 float Shoot_Speed;
	 float Shoot_Angle;
    float Gimbal_Yaw_Angle;
    float Gimbal_Yaw_Velocity;
	 		float Absolute_Angle[4];//绝对角度
	 float Error[4];	
	}Measure;
 
	 struct 
   {
    int16_t Chassis_Velocity[4];
		int16_t Chassis_Angel[4];
    int16_t Shoot_Speed;
	  int16_t Shoot_Angle;
   }Output;

  struct 
  { 
    int16_t Chassis_Velocity[4];
		int16_t Chassis_Angel[4];

  }SendValue;
	  struct 
  { 
 	int16_t now_state[4];//now_posation
	int16_t last_state[4];//old_posation
    float Chassis_Angle[4];
		float Chassis_Angle_last[4];
	  float	Chassis_Angle_now[4];
    float	Chassis_Angle_average[3][4];
    float Grab[2][4];
float need_trigger;
float Calibrate_State[4]; 
	float Error[4];
  float K[4];
	bool Power_Up_Retain;
	bool Vision_Retain;
  }trigger;
		float Power_Max;
	struct {
float Chassis_Power;
	float Update_Flag;
	float Persent;
  float capVotage;
	float Voltage;
	bool Mode_State;
  bool Mode;
	float Power_Max;
	}Supercap;

}Chassis_Info_Typedef;

extern Chassis_Info_Typedef Chassis_Info;


typedef struct 
{
	  struct 
  { 
  bool Shoot_Grap;
  float Shoot_DP;
  float Symbol;
  float Return_Time;
	float Stuck_Times;
  float Back_Time;	
  float Last_Current;
  float Output;
	}Shoot;
	 struct 
  { 
//热量
  float ShootTime;
	float Shoot_Time;
  float SYS_Qres;  //剩余热量
	float Last_SYS_Qrse;
  float BulletHeat17;  //每发17mm子弹产生的热量
  float Qres;
	float Shoot_Speed;
  uint8_t Qres_test[4];			
	float ShootCount;
	float Last_Shoot_time;
	}HeatCtrl;
	}Shoot_Info_Typedef;

extern Shoot_Info_Typedef Shoot_Info;
	
typedef struct 
{
	uint8_t Flag;//数据标志
	uint8_t Last_Flag;//上一次数据
}Chassis_Data_State_Typedef;
extern Chassis_Data_State_Typedef Chassis_Data_State;

typedef struct
{
   float  Vx;
   float 	Vy;
   float 	Wz;
	 float  diff_angle;
}Gimbal_Coordinate_System_Typedef;


extern Gimbal_Coordinate_System_Typedef Gimbal_Coordinate_System;

typedef struct 
{
	struct{
	 float Gimbal_Yaw_Angle;

	}Target;
  struct
  {
    float Vx;
    float Vy;
    float Vw;
  } Move;
 
 struct{
		
    float Gimbal_Yaw_Angle;
    float Gimbal_Yaw_Gyro;
	}Measure;

   struct{
    float Power_Up_Retain;
		float Revival_Calibration_Grap;
	}Symbol;
	 
	  struct{
    float Last_Yaw_PID_Output;
		
	}Vision;
 
	  float COS;
    float SIN;
	  float Angle_gap;
	 float Mid_angle;
	float K_spin;
	float angle_gap_180;
	int16_t SendValue[4];
	int16_t Yaw_Output;
  int16_t Shoot_Output;
	float Gimbal_Yaw_Err;
	float Vision_Yaw_Err;


Control_Mode_Typedef Control_Mode;
	
}Control_Info_Typedef;


typedef struct
{
    float K1;
    float K2;
    float K3;
  	float K4;

    float A;
    float B;
    float C;

    float Delta;
    float Sqrt;

    float K;
    float Power_Max;
    float PowerBuff_Max;
    float Power_Allin;
    float Power_Limit[4];
    float Menbership[4];
    float Torque[4];

    float Err_Upper;
    float Err_Lower;
    float Err[4];

    struct
    {
        float Torque2_Sum;
        float Omiga2_Sum;
        float Power_Sum;
        float Err_Sum;
			  float TO2_Sum;
        float Menbership_Sum;
    } Sum;
    struct
    {
        float Power_In[4];
        float Torque[4];
        float Omiga[4];
        float Torque_2[4];
        float Omiga_2[4];
    } Target;

} Power_Ctrl_Typedef;



extern Power_Ctrl_Typedef PowerCtrl_Info[2];
extern Control_Info_Typedef Control_Info;

#endif //CONTROL_TASK_H
