#ifndef CONTROL_TASK_H
#define CONTROL_TASK_H
#include "cmsis_os.h"

typedef struct{
	
	struct
	{
	
 float  Chassis_Power;
 int flag;
 int16_t Current;
	int16_t Cap_Percent;
	int16_t Votage;
	float Power_energy;
	uint8_t Power_energy_int[4];
	}Supercapacitor;
	
	
	
	
	
	
	struct
	{
	int16_t now_state[5];//now_posation
	int16_t last_state[5];//old_posation
	int8_t contin[3][5];
	float angle_to_adjust[5];
	int16_t count[4];
	int16_t	calibrate_symbol[5];//Mark of calibration
	}trigger;//switch
	
	struct
	{
		float angle_f[5];//first angle_zero
		float angle_s[5];//second angle_zero
    float angle_zero[3][5];//angle_zero


		
	}record_abs;
	
	
	
	struct
{
int16_t advance[5];
int16_t course[5];

}Wheel;
	
	struct
{
float course[5];

}Error;	

	
	
	struct
	{
	float target[5];
	float last_target[5];
	}advace;
	
	struct
	{
	float target[5];
	
	}course;
	
		struct
	{
	int8_t symbol;
	
	}mode;
	
	float angle[5];
	float Fbangle[5];
	float Vw,Vx,Vy;
	float last_Vx,last_Vy,last_Vw;
  float angle_v_k[5];	
	float Ramp_k_angle;
	float interim_x,interim_y;
	
	
	
	
struct{
    float target;
    int16_t output;
	////////////////////////////////卡弹判断
	  int16_t time;
	  float symbol;
	  int16_t back_time;
	  int16_t K_1;
	////////////////////////////////
	struct 
	{
	 float Heat_Ctrl_Err;
	 int16_t Shoot_Count;
	int16_t Shoot_Time;
		int16_t Last_Shoot_time;
	float 	BulletFeed;
	float 	Tigger_Speed;
	}Heat;
	
//////////////////////////////	
}	shoot;
float actual_error[5];	
float Power_Max;
float Ramp_k_y,Ramp_k_x;
float turn_k[4];

 int16_t need_clibrate;


}Chassis_Info_Typedef;
	






typedef enum
{
advace,
course_angle,
course_velctory,

}PID_wheel_num;
	

typedef enum
{
OUT,
Normal,
Calibrate,
Auto_aim,
Independent,
Search,
}MODE_num;




typedef struct
{
float target;
int16_t output;
float angle_differ[2];
	
	
	struct{
int16_t patrol_count_time;
float patrol_yaw_k,patrol_yaw_angle,patrol_yaw_speed;
float patrol_yaw_target,patrol_yaw_change,patrol_yaw_act;
int16_t patrol_time,patrol_count;
	}patrol;
	
	
	float yaw_error[2];
	float yaw_bf;

}YAW_Info_Typedef;











typedef struct
{
float Vx;
float Vy;
float Vz;
uint8_t spin;
}Navagation_Info_Typedef ;









typedef struct
{
    float K1;
    float K2;
    float K3;
    // ??????
    
    float A;
    float B;
    float C;
    // ???????
    float Delta;
    float Sqrt;
    // ??????????
    
    float K;
    float Power_Max;//????
    float PowerBuff_Max;
    float Power_Allin;//???????
    float Power_Limit[4];//??????
    float Menbership[4];//???
    float Torque[4];//????

    float Err_Upper;//????????
    float Err_Lower;//????????
    float Err[4];//?????????????
    struct
    {
        float Torque2_Sum;
        float Omiga2_Sum;
        float Power_Sum;
        float Err_Sum;
	      float Menbership_Sum;
    } Sum;//??????
    struct
    {
        float Power_In[4];
        float Torque[4];
        float Omiga[4];
        float Torque_2[4];
        float Omiga_2[4];
    } Target;//???????

} Power_Ctrl_Typedef;

////////////////////////////////////////
///
typedef struct{
float chassis_advace_limit[5];




}test_Typedef;
/////////////////////////////////////
/////测试用结构体变量



extern Navagation_Info_Typedef Navagation;
extern YAW_Info_Typedef YAW_Info;
extern Chassis_Info_Typedef Chassis_Info;
extern Power_Ctrl_Typedef PowerCtrl_Info[2];

extern  test_Typedef test_F;



#endif