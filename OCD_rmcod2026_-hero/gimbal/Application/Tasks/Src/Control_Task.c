/* USER CODE BEGIN Header */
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

/* Includes ------------------------------------------------------------------*/
#include "cmsis_os.h"
#include "Control_Task.h"
#include "INS_Task.h"
#include "Vision_Task.h"
#include "remote_control.h"
#include "motor.h"
#include "tim.h"
#include "bsp_uart.h"
#include "usart.h"
#include <stdio.h>
#include <stdarg.h>
#include "string.h"
#include "bsp_buzzer.h"
#include "bsp_ADC.h"
/* Private variables ---------------------------------------------------------*/

Control_Info_Typedef Control_Info;
 
/* Private function prototypes -----------------------------------------------*/
static void Control_Task_Init(void);
static void Gimbal_Mode_Update(Control_Info_Typedef *Control_Info);
static void Gimbal_Measure_Update(Control_Info_Typedef *Control_Info);
static void Gimbal_Taget_Update();
static void Gimbal_Control_Update(Control_Info_Typedef *Control_Info);
static void Gimbal_Output_Update(Control_Info_Typedef *Control_Info);
static void Shoot_Measure_Update(Control_Info_Typedef *Control_Info);
static void Shoot_Target_Update(Control_Info_Typedef *Control_Info);
static void Shoot_Control_Update(Control_Info_Typedef *Control_Info);

PID_Info_TypeDef PID_Shoot[3];
PID_Info_TypeDef PID_Trigger[2];

PID_Info_TypeDef PID_Pitch_Vision[2];
PID_Info_TypeDef PID_Yaw_Vision[2];

PID_Info_TypeDef PID_Pitch_KeyBoard[2];
PID_Info_TypeDef PID_Yaw_KeyBoard[2];

PID_Info_TypeDef PID_Pitch_NORMAL_CONTROL[2];
PID_Info_TypeDef PID_Yaw_NORMAL_CONTROL[2];

PID_Info_TypeDef PID_Pitch_Vision_Angle;
PID_Info_TypeDef PID_Yaw_Vision_Angle;

PID_Info_TypeDef PID_Pitch_Vision_Velocity;
PID_Info_TypeDef PID_Yaw_Vision_Velocity;

float PID_Pitch_Vision_Angle_Param[7]  = {1,0.f,0,0,0,0.f,7};
float PID_Pitch_Vision_Velocity_Param[7] =  {1.1,0,0,0,0,0,10};

float PID_Yaw_Vision_Angle_Param[7]  = {150,0.f,0,0,0,0.f,8000};
float PID_Yaw_Vision_Velocity_Param[7] = {115,0,12,0,0,0,20000};

float PID_Yaw_NORMAL_CONTROL_Angle_Param[7] = {35,0.f,0,0,0,0.f,12000};
float PID_Yaw_NORMAL_CONTROL_Velocity_Param[7] = {30,5.0,0,0,0,100,15000};

float PID_pitch_NORMAL_CONTROL_Angle_Param[7] = {0.7,0,0,0,0.f,0.f,10.f};
float PID_pitch_NORMAL_CONTROL_Velocity_Param[7] = {0.7f,0.0,0,0,0,0.0,10.f};



float PID_Shoot_Velocity_Param[7]  = {13.f,0.1f,0,0,0,5000.f,12000.f};

float PID_Trigger_Angle_Param[7]     = {30.f,0.1f,0,0,0,2000,12000};
float PID_Trigger_Velocity_Param[7]  = {13.f,0.1f,0,0,0,5000.f,12000.f};

bool projectile_reload;   //检测拨弹盘

bool Machine_Star_reload;  //英雄使/失状态

bool Vision_Transform_Normal;  //自瞄转正常状态

bool Vision_Lose_Transform_Normal;  //丢失自瞄转正常状态

float yaw_vasion_taget;    //自瞄时使用的实际yaw目标值

float pitch_vasion_taget;   //自瞄时使用的实际pitch目标值

/* USER CODE BEGIN Header_Control_Task */
/**
* @brief Function implementing the StartControlTas thread.
* @param argument: Not used
* @retval Noneppp
*/
/* USER CODE END Header_Control_Task */

void Control_Task(void const * argument)
{
  /* USER CODE BEGIN Control_Task */
   TickType_t systick = 0;

   Control_Task_Init();

  /* Infinite loop */
  for(;;)
  {
    systick = osKernelSysTick();
  
		Gimbal_Mode_Update(&Control_Info);
    Gimbal_Measure_Update(&Control_Info);
		Gimbal_Taget_Update();
		Gimbal_Control_Update(&Control_Info);
		Gimbal_Output_Update(&Control_Info);
		Shoot_Measure_Update(&Control_Info);
		Shoot_Target_Update(&Control_Info);
    Shoot_Control_Update(&Control_Info);
		

	Usart_Justfloat_Transmit(INS_Info.Pitch_Angle,INS_Info.Roll_Angle,INS_Info.Yaw_Angle);
    osDelayUntil(&systick,1);
  }
  /* USER CODE END Control_Task */
}

static void Control_Task_Init(void){

	PID_Init(&PID_Shoot[0],PID_POSITION,PID_Shoot_Velocity_Param);
	PID_Init(&PID_Shoot[1],PID_POSITION,PID_Shoot_Velocity_Param);
	PID_Init(&PID_Shoot[2],PID_POSITION,PID_Shoot_Velocity_Param);
	
	PID_Init(&PID_Trigger[0],PID_POSITION,PID_Trigger_Angle_Param);
	PID_Init(&PID_Trigger[1],PID_POSITION,PID_Trigger_Velocity_Param);

	
	PID_Init(&PID_Pitch_NORMAL_CONTROL[0],PID_POSITION,PID_pitch_NORMAL_CONTROL_Angle_Param);
	PID_Init(&PID_Pitch_NORMAL_CONTROL[1],PID_POSITION,PID_pitch_NORMAL_CONTROL_Velocity_Param);
	
	PID_Init(&PID_Yaw_NORMAL_CONTROL[0],PID_POSITION,PID_Yaw_NORMAL_CONTROL_Angle_Param);
	PID_Init(&PID_Yaw_NORMAL_CONTROL[1],PID_POSITION,PID_Yaw_NORMAL_CONTROL_Velocity_Param);
	
	PID_Init(&PID_Pitch_Vision_Angle,PID_POSITION,PID_Pitch_Vision_Angle_Param);
  PID_Init(&PID_Pitch_Vision_Velocity,PID_POSITION,PID_Pitch_Vision_Velocity_Param);
	
	PID_Init(&PID_Yaw_Vision_Angle,PID_POSITION,PID_Yaw_Vision_Angle_Param);
  PID_Init(&PID_Yaw_Vision_Velocity,PID_POSITION,PID_Yaw_Vision_Velocity_Param);
	
	
}


static inline void normalize_angle(float* angle)
{
    while (*angle > 180.0f)
        *angle -= 360.0f;
    while (*angle < -180.0f)
        *angle += 360.0f;
}


static void Gimbal_Mode_Update(Control_Info_Typedef *Control_Info)
{
    // 遥控器丢失时直接关闭云台和射击功能
    if(remote_ctrl.rc_lost == 1)
    {
        Control_Info->Gimbal.Mode = GIMBAL_OFF;
        Control_Info->Shoot.Mode = SHOOTER_OFF;
        return;
    }
    
    // 更新视觉状态标志
    Vision_Lose_Transform_Normal = (Vision_Info.Distance > 0) ? 1 : 0;
    
    // 只在遥控模式下处理控制逻辑
    if(Control_Info->Control_Mode != CONTROL_REMOTE)
    {
        Control_Info->Gimbal.Mode = GIMBAL_OFF;
        Control_Info->Shoot.Mode = SHOOTER_OFF;
        return;
    }
    
    // 根据遥控器开关状态设置不同的工作模式
    switch(remote_ctrl.rc.s[0])
    {
			case 1:                    // 右侧开关处于上面
            if(remote_ctrl.rc.s[1] == 1)
            {
							// 左侧开关也处于上面 - 启动射击模式
                Control_Info->Shoot.Mode = SHOOTER_NORMAL;
            }
            else if(remote_ctrl.rc.s[1] == 3)
            {
                // 左侧开关处于中间 - 小陀螺模式
                Control_Info->Gimbal.Mode = CONTROL_GYR_CONTROL;
                Control_Info->Shoot.Mode = SHOOTER_OFF;
            }
            else
            {
                // 其他情况关闭射击
                Control_Info->Shoot.Mode = SHOOTER_OFF;
            }
            break;
            
        case 2: // 右侧开关处于下位 - 紧急停止
            Control_Info->Gimbal.Mode = GIMBAL_OFF;
            Control_Info->Shoot.Mode = SHOOTER_OFF;
            break;
            
        case 3: // 右侧开关处于中间
            if(remote_ctrl.rc.s[1] == 1)
            {
							// 左侧开关处于上面 - 视觉模式或普通控制模式
                Control_Info->Gimbal.Mode = Vision_Lose_Transform_Normal ? 
                                          GIMBAL_VISION : CONTROL_NOMAL_CONTROL;
            }
            else if(remote_ctrl.rc.s[1] == 3)
            {
                // 左侧开关也处于中间- 普通控制模式
                Control_Info->Gimbal.Mode = CONTROL_NOMAL_CONTROL;
                Control_Info->Shoot.Mode = SHOOTER_OFF;
            }
            else
            {
                // 其他情况关闭射击
                Control_Info->Shoot.Mode = SHOOTER_OFF;
            }
            break;
            
        default:
                                                          // 默认情况下关闭云台和射击
            Control_Info->Gimbal.Mode = GIMBAL_OFF;
            Control_Info->Shoot.Mode = SHOOTER_OFF;
            break;
    }
}

static void Gimbal_Measure_Update(Control_Info_Typedef *Control_Info){      //yaw和pitch的测量值

   Control_Info->Gimbal.Measure.Pitch_Angle = INS_Info.Roll_Angle; 
	 Control_Info->Gimbal.Measure.Yaw_Angle   = INS_Info.Yaw_Angle;
   Control_Info->Gimbal.Measure.Pitch_Gyro  = INS_Info.Gyro[1]; 
	 Control_Info->Gimbal.Measure.Yaw_Gyro    = INS_Info.Yaw_Gyro;
	
}


static void Gimbal_Taget_Update()                                               //从遥控器获取目标值
{
		
    // 公共默认动作：当不需要特殊控制时，目标等于当前测量值
    float default_pitch = Control_Info.Gimbal.Measure.Pitch_Angle;
    float default_yaw   = Control_Info.Gimbal.Measure.Yaw_Angle;

    if (Control_Info.Control_Mode == CONTROL_REMOTE)
    {
        if ((Control_Info.Gimbal.Mode == CONTROL_NOMAL_CONTROL) ||
            (Control_Info.Gimbal.Mode == CONTROL_GYR_CONTROL))
        {
            if (Machine_Star_reload == 1)
            {
                if (Vision_Transform_Normal == 1)
                {
                    Control_Info.Gimbal.Target.Pitch_Angle = default_pitch;
                    Control_Info.Gimbal.Target.Yaw_Angle   = default_yaw;
                    Vision_Transform_Normal = 0;
                }

                if (Vision_Transform_Normal == 0)
                {                  
                        Control_Info.Gimbal.Target.Pitch_Angle += remote_ctrl.rc.ch[1] * 0.00009f;
                        Control_Info.Gimbal.Target.Yaw_Angle += -remote_ctrl.rc.ch[0] * 0.0004f;
                }
            }
            else   // Machine_Star_reload == 0
            {
                Control_Info.Gimbal.Target.Pitch_Angle = default_pitch;
                Control_Info.Gimbal.Target.Yaw_Angle   = default_yaw;
                Machine_Star_reload = 1;
            }
        }
        else if (Control_Info.Gimbal.Mode == GIMBAL_VISION)
        {
            if (Vision_Info.Distance > 0)
            {
                Control_Info.Gimbal.Target.Pitch_Angle = Vision_Info.Target_Pitch;
                Control_Info.Gimbal.Target.Yaw_Angle   = -Vision_Info.Target_Yaw;
            }
            else
            {
                Control_Info.Gimbal.Target.Pitch_Angle = -default_pitch;
                Control_Info.Gimbal.Target.Yaw_Angle   = -default_yaw;
            }

            Vision_Transform_Normal = 1;
        }
        else if (Control_Info.Gimbal.Mode == GIMBAL_OFF)
        {
            Control_Info.Gimbal.Target.Pitch_Angle = default_pitch;
            Control_Info.Gimbal.Target.Yaw_Angle   = default_yaw;
            Machine_Star_reload = 0;
        }
        else
        {
            // 默认情况也设为目标等于当前位置
            Control_Info.Gimbal.Target.Pitch_Angle = default_pitch;
            Control_Info.Gimbal.Target.Yaw_Angle   = default_yaw;
        }
    }
    else
    {
        Control_Info.Gimbal.Target.Pitch_Angle = default_pitch;
        Control_Info.Gimbal.Target.Yaw_Angle   = default_yaw;
    }

    // 归一化Yaw角至[-180, 180]
    normalize_angle(&Control_Info.Gimbal.Target.Yaw_Angle);
 		
}




static void Gimbal_Control_Update(Control_Info_Typedef *Control_Info)      //pid处理
{

 if(Control_Info->Gimbal.Mode == CONTROL_NOMAL_CONTROL || Control_Info->Gimbal.Mode == CONTROL_GYR_CONTROL)

 { 
	 
	 	   Control_Info->Gimbal.Yaw_Err = (Control_Info->Gimbal.Target.Yaw_Angle - INS_Info.Yaw_Angle);       
	 
       // 归一化Yaw角至[-180, 180]
       normalize_angle(&Control_Info->Gimbal.Target.Yaw_Angle);

		   VAL_LIMIT(Control_Info->Gimbal.Target.Pitch_Angle,-30,33);      //pitch轴角度限幅
		   			
    	 PID_Calculate(&PID_Pitch_NORMAL_CONTROL[0],Control_Info->Gimbal.Target.Pitch_Angle,Control_Info->Gimbal.Measure.Pitch_Angle);
	
       PID_Calculate(&PID_Pitch_NORMAL_CONTROL[1],PID_Pitch_NORMAL_CONTROL[0].Output,Control_Info->Gimbal.Measure.Pitch_Gyro);
	
	     
	     PID_Calculate(&PID_Yaw_NORMAL_CONTROL[0],Control_Info->Gimbal.Yaw_Err,0);
	     
	     PID_Calculate(&PID_Yaw_NORMAL_CONTROL[1],PID_Yaw_NORMAL_CONTROL[0].Output,Control_Info->Gimbal.Measure.Yaw_Gyro);
			
	
	
	
	
	
 }
 if(Control_Info->Gimbal.Mode == GIMBAL_VISION)
 {
	 
	    yaw_vasion_taget = -Control_Info->Gimbal.Target.Yaw_Angle;            //将自瞄发过来的值反一下
	    pitch_vasion_taget = -Control_Info->Gimbal.Target.Pitch_Angle;
	 
 	 	  Control_Info->Gimbal.Yaw_Err = (yaw_vasion_taget - INS_Info.Yaw_Angle);
			
      // 归一化Yaw角至[-180, 180]
      normalize_angle(&Control_Info->Gimbal.Target.Yaw_Angle);

    	PID_Calculate(&PID_Pitch_Vision_Angle,pitch_vasion_taget,Control_Info->Gimbal.Measure.Pitch_Angle);
      PID_Calculate(&PID_Pitch_Vision_Velocity,PID_Pitch_Vision_Angle.Output,Control_Info->Gimbal.Measure.Pitch_Gyro);
	
	    PID_Calculate(&PID_Yaw_Vision_Angle,Control_Info->Gimbal.Yaw_Err,0);
	    PID_Calculate(&PID_Yaw_Vision_Velocity,PID_Yaw_Vision_Angle.Output,Control_Info->Gimbal.Measure.Yaw_Gyro);
 
	 

 }


}

   

//----------------------------------------------------------------------------------------------------------------------------------------------------------------

static void Shoot_Measure_Update(Control_Info_Typedef *Control_Info)
{
   Control_Info->Shoot.Measure.ShootUpSpeed=DJI_Motor[0].Data.Velocity;      //摩擦轮实际值
   Control_Info->Shoot.Measure.ShootLeftSpeed=DJI_Motor[1].Data.Velocity;
   Control_Info->Shoot.Measure.ShootRightSpeed=DJI_Motor[2].Data.Velocity;

   Control_Info->Shoot.Measure.TriggerAngle=DJI_Motor[4].Data.AngleSum;         //拨弹盘实际值
   Control_Info->Shoot.Measure.TriggerSpeed=DJI_Motor[4].Data.Velocity;
}



static void Shoot_Target_Update(Control_Info_Typedef *Control_Info)
{
	if(Control_Info->Shoot.Mode == SHOOTER_NORMAL)              //目标值赋值
	{
   Control_Info->Shoot.Target.ShootUpSpeed   =2000.0f;              //摩擦轮转数赋值
   Control_Info->Shoot.Target.ShootLeftSpeed =2000.0f;
   Control_Info->Shoot.Target.ShootRightSpeed=2000.0f;		
		if(remote_ctrl.rc.ch[4]>500 && projectile_reload != 1)       //拨弹盘转一次且将is_reload赋值为1
		 {
				projectile_reload = 1;
				Control_Info->Shoot.Target.TriggerAngle -= 60.0f;       //拨弹盘目标角度赋值
		 }
		 if(remote_ctrl.rc.ch[4] == 0 && projectile_reload == 1)     //拨弹盘不转动且将is_reload赋值为0 令拨弹盘目标值赋值过程只能进行一次（每次拨动遥控器时）
		{
//		 Control_Info->Shoot.Target.TriggerAngle=DJI_Motor[4].Data.Angle;
			projectile_reload = 0;
			
		 }   

	 }
	if(Control_Info->Shoot.Mode == SHOOTER_OFF)
  {
   Control_Info->Shoot.Target.ShootUpSpeed   =0;             
   Control_Info->Shoot.Target.ShootLeftSpeed =0;
   Control_Info->Shoot.Target.ShootRightSpeed=0;
	
	 Control_Info->Shoot.Target.TriggerAngle=DJI_Motor[4].Data.AngleSum;
		
	}

}

static void Shoot_Control_Update(Control_Info_Typedef *Control_Info)
{

		if(Control_Info->Shoot.Mode == SHOOTER_NORMAL)                          //pid处理
		 {
PID_Calculate(&PID_Shoot[0],Control_Info->Shoot.Target.ShootUpSpeed,Control_Info->Shoot.Measure.ShootUpSpeed); 			 //摩擦轮
			 
PID_Calculate(&PID_Shoot[1],Control_Info->Shoot.Target.ShootLeftSpeed,Control_Info->Shoot.Measure.ShootLeftSpeed);
			 
PID_Calculate(&PID_Shoot[2],Control_Info->Shoot.Target.ShootRightSpeed,Control_Info->Shoot.Measure.ShootRightSpeed);



			 
PID_Calculate(&PID_Trigger[0],Control_Info->Shoot.Target.TriggerAngle,DJI_Motor[4].Data.AngleSum);             //拨弹盘 todo angel->anglesum
	
PID_Calculate(&PID_Trigger[1],PID_Trigger[0].Output, DJI_Motor[4].Data.Velocity);
		   
   	 }
		 if(Control_Info->Shoot.Mode == SHOOTER_OFF)
		 {
		     if(Control_Info->Shoot.Measure.ShootUpSpeed >1000)
				 {
				 PID_Calculate(&PID_Shoot[0],Control_Info->Shoot.Target.ShootUpSpeed,Control_Info->Shoot.Measure.ShootUpSpeed);
				 }
				 else PID_Shoot[0].Output=0;
				 
		     if(Control_Info->Shoot.Measure.ShootLeftSpeed >1000)
				 {
				 PID_Calculate(&PID_Shoot[1],Control_Info->Shoot.Target.ShootLeftSpeed,Control_Info->Shoot.Measure.ShootLeftSpeed);
				 }
		     else PID_Shoot[1].Output=0;
			 
				 if(Control_Info->Shoot.Measure.ShootRightSpeed >1000)
				 {
				 PID_Calculate(&PID_Shoot[2],Control_Info->Shoot.Target.ShootRightSpeed,Control_Info->Shoot.Measure.ShootRightSpeed);				 
				 }
			   else PID_Shoot[2].Output=0;
		 }	
		 
 }



 //--------------------------------------------------------------------------------------------------------------------------------------------------------------------
static void Gimbal_Output_Update(Control_Info_Typedef *Control_Info)     //pid处理结果赋给发送值
{
	
		
	if(Control_Info->Gimbal.Mode == CONTROL_NOMAL_CONTROL || Control_Info->Gimbal.Mode == CONTROL_GYR_CONTROL)
	 {
				 
		Control_Info->SendValue[1] = (int16_t)(PID_Yaw_NORMAL_CONTROL[1].Output);
		 
		Control_Info->Gimbal.Output.Pitch =  (PID_Pitch_NORMAL_CONTROL[1].Output);
		 	 
	 }
	 if(Control_Info->Gimbal.Mode == GIMBAL_VISION)
	 {
		 
	 	Control_Info->SendValue[1] = (int16_t)(PID_Yaw_Vision_Velocity.Output);
		 
		Control_Info->Gimbal.Output.Pitch =  (PID_Pitch_Vision_Velocity.Output);
	 
	 }
	 
	 if(Control_Info->Gimbal.Mode == GIMBAL_OFF)
		 
   {
		 Control_Info->SendValue[1] =0; 		
	 }
	 
	 
   if(Control_Info->Shoot.Mode == SHOOTER_NORMAL)
  {
	
		Control_Info->TriggerValue[0] = (int16_t)(PID_Trigger[1].Output);
 
		Control_Info->ShootValue[0] = (int16_t)(PID_Shoot[0].Output);
		Control_Info->ShootValue[1] = (int16_t)(PID_Shoot[1].Output);
		Control_Info->ShootValue[2] = (int16_t)(PID_Shoot[2].Output);		

	
   }	 
	 		
	
	if(Control_Info->Shoot.Mode == SHOOTER_OFF)
	{
		 Control_Info->TriggerValue[0] = (int16_t)(PID_Trigger[1].Output);	
	   Control_Info->TriggerValue[0] = 0;	
		 Control_Info->ShootValue[0]=(int16_t)(PID_Shoot[0].Output);	
		 Control_Info->ShootValue[1]=(int16_t)(PID_Shoot[1].Output);			
		 Control_Info->ShootValue[2]= (int16_t)(PID_Shoot[2].Output);
				
   }

	
}



