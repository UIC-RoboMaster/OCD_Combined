#include "Control_Task.h"
#include "bsp_can.h"
#include "cmsis_os.h"
#include "Motor.h"
#include "pid.h"
#include "CAN_Task.h"
#include "remote_control.h"
#include "math.h"
#include "INS_Task.h"
#include "Vision_Task.h"
#include "bsp_uart.h"
#include "Image_Transmission.h"

Gimbal_Info_Typetef Gimbal_Info;

PID_Info_TypeDef PID_Shoot[2];

PID_Info_TypeDef PID_Pitch[2];
PID_Info_TypeDef PID_Yaw[2];
 
PID_Info_TypeDef PID_Vision_YAW[2];
PID_Info_TypeDef PID_Vision_Pitch[2];
PID_Info_TypeDef PID_Vision_Buff_Pitch[2];

float PID_Pitch_Param[7] = {0.8f, 0.f, 0.1f,0.f, 0.1f, 5.f, 30.f};
float PID_Pitch_Param1[7] = {-1.6f, 0.f, 0.2f,0.f, 0.f, 2.5f, 7.f};

float PID_Yaw_Param[7] = {0.50f, 0.f, 0.1f,0.f, 0.f, 0.f, 50.f};
float PID_Yaw_Param1[7] = {1.1f, 0.f, 0.2f, 0.3f,0.f, 1.2f, 5.f};

//float PID_Yaw_Param[7] = {0.5f, 0.f, 0.1f, 0.f,0.f, 0.f, 50.f};
//float PID_Yaw_Param1[7] = {1.f, 0.1f, 0.f, 0.f,0.f, 1.2f, 3.f};

float PID_Pitch_Vision_Angle_Param[7] = {0.88f, 0.f, 0.15f,0.f, 0.1f, 5.f, 30.f};
float PID_Pitch_Vision_Velocity_Param[7] = {-1.48f, 0.f, 0.05f,0.f, 0.f, 2.5f, 7.f};


float PID_Pitch_Vision_Buff_Angle_Param[7] = {1.68f, 0.f, 0.15f,0.f, 0.1f, 5.f, 30.f};
float PID_Pitch_Vision_Buff_Velocity_Param[7] = {-0.58f, 0.f, 0.05f,0.f, 0.f, 2.5f, 7.f};

float PID_Yaw_Vision_Angle_Param[7] = {0.70f, 0.f, 0.1f,0.f, 0.f, 0.f, 50.f};
float PID_Yaw_Vision_Velocity_Param[7] = {1.3f, 0.f, 0.2f, 0.3f,0.f, 1.2f, 5.f};



float PID_Shoot_Param[7] = {15.f, 0.1f, 0.f,0.f, 0.f, 5000.f, 12000.f};

bool Q_FLAG;
bool D_FLAG;
bool A_FLAG;
TickType_t systick ;
void Limit_Angle(float *Input, float Max, float Min);

void Gimbal_Task();
void Gimbal_Init();
void Gimbal_Mode_Control();
void Shoot_Mode_Control();
void Shoot_Control();
static float SpeedAdapt(float real_S , float min_S, float max_S,float up_num , float down_num);
void Control_Task(void const *argument)
{
	/* USER CODE BEGIN Control_Task */
	
	PID_Init(&PID_Pitch[0], PID_POSITION, PID_Pitch_Param);
	PID_Init(&PID_Pitch[1], PID_POSITION, PID_Pitch_Param1);
	PID_Init(&PID_Yaw[0], PID_POSITION, PID_Yaw_Param);
	PID_Init(&PID_Yaw[1], PID_POSITION, PID_Yaw_Param1);
	PID_Init(&PID_Shoot[0], PID_POSITION, PID_Shoot_Param);
	PID_Init(&PID_Shoot[1], PID_POSITION, PID_Shoot_Param);

	PID_Init(&PID_Vision_YAW[0], PID_POSITION, PID_Yaw_Vision_Angle_Param);
	PID_Init(&PID_Vision_YAW[1], PID_POSITION, PID_Yaw_Vision_Velocity_Param);
	PID_Init(&PID_Vision_Pitch[0], PID_POSITION, PID_Pitch_Vision_Angle_Param);
	PID_Init(&PID_Vision_Pitch[1], PID_POSITION, PID_Pitch_Vision_Velocity_Param);
	PID_Init(&PID_Vision_Buff_Pitch[0], PID_POSITION, PID_Pitch_Vision_Buff_Angle_Param);
	PID_Init(&PID_Vision_Buff_Pitch[1], PID_POSITION, PID_Pitch_Vision_Buff_Velocity_Param);
	
	Gimbal_Info.Target.Pitch_Angle = INS_Info.Roll_Angle;
	Gimbal_Info.Target.Yaw_Angle = INS_Info.Yaw_Angle;
	
	Gimbal_Info.Shoot.Target.ShootSpeed = 6200;
	/* Infinite loop */
	for (;;)
	{
		systick=osKernelSysTick();
		Gimbal_Mode_Control();
		Shoot_Mode_Control();
		Gimbal_Task();
		Shoot_Control();
		
		Gimbal_Info.Chassmsi_Yaw = bit8TOfloat32(Gimbal_Info.Chassmsi_Init_Yaw);
		

		

		
		Usart_Justfloat_Transmit(	Vision_Info.Target_Yaw, INS_Info.Yaw_Angle,	0 );
		
		osDelay(1);
	}
	/* USER CODE END Control_Task */
}

void Limit_Angle(float *Input, float Max, float Min)
{
	if ((*Input) < (Min))
	{
		(*Input) = (Min);
	}
	else if ((*Input) > (Max))
	{
		(*Input) = (Max);
	}
}

void Gimbal_Mode_Control()
{



		if(remote_ctrl.rc.s[0] == 1&&remote_ctrl.rc.s[1]  == 1){
		
	   Gimbal_Info.Control_Mode = Gimbal_KeyBoard;
		
		}else{
		
		Gimbal_Info.Control_Mode = Gimbal_Remote;		
	
	}
		
		if(Gimbal_Info.Control_Mode == Gimbal_Remote){
		
				if (remote_ctrl.rc.s[0] == 1)
		{

			Gimbal_Info.Gimbal_Mode = Gimbal_Vision;
		}
		else if (remote_ctrl.rc.s[0] == 3)
		{

			Gimbal_Info.Gimbal_Mode = Gimbal_Enable;
			
		}
		else if (remote_ctrl.rc.s[0] == 2)
		{

			Gimbal_Info.Gimbal_Mode = Gimbal_WEAK;
		}
	
	}

		 if(Gimbal_Info.Control_Mode == Gimbal_KeyBoard){
	
	if(remote_ctrl.mouse.press_r == 1) Gimbal_Info.Gimbal_Mode =Gimbal_Vision;
			
			else Gimbal_Info.Gimbal_Mode = Gimbal_Enable;
	
    	}

			if(Gimbal_Info.Gimbal_Mode == Gimbal_Vision){
			
				Gimbal_Info.Vision_Flag = 1;
			
			}else {
			
			Gimbal_Info.Vision_Flag = 0;
				
			}
			
		
		
}
void Gimbal_Task()
{
	
	   Gimbal_Info.Measure.Pitch_Angle = INS_Info.Roll_Angle;
	 Gimbal_Info.Measure.Yaw_Angle   = INS_Info.Yaw_Angle;


	if(remote_ctrl.rc_lost == 0){
	
	if (Gimbal_Info.Control_Mode == Gimbal_Remote)
	{

	if (Gimbal_Info.Gimbal_Mode == Gimbal_Enable)
	{

		Gimbal_Info.Target.Yaw_Angle += -remote_ctrl.rc.ch[0] * 0.00040f;
		Gimbal_Info.Target.Pitch_Angle += remote_ctrl.rc.ch[1] * 0.0004f;
	}
	else if (Gimbal_Info.Gimbal_Mode == Gimbal_Vision)
	{
	
				if(Vision_Info.Distance <= 0 ){
			
		Gimbal_Info.Target.Yaw_Angle = INS_Info.Yaw_Angle;
		Gimbal_Info.Target.Pitch_Angle = INS_Info.Roll_Angle;
		Gimbal_Info.Target.Yaw_Angle += -remote_ctrl.rc.ch[0] * 0.00040f;
		Gimbal_Info.Target.Pitch_Angle += remote_ctrl.rc.ch[1] * 0.0004f;	
	  Gimbal_Info.Target.Last_Pitch_Angle	=Gimbal_Info.Target.Pitch_Angle ;
		Gimbal_Info.Target.Last_Yaw_Angle	= Gimbal_Info.Target.Yaw_Angle ;
			
			}else{
		
			Gimbal_Info.Target.Yaw_Angle = Vision_Info.Target_Yaw;
			Gimbal_Info.Target.Pitch_Angle = Vision_Info.Target_Pitch;
//			Gimbal_Info.Target.Last_Pitch_Angle =  Gimbal_Info.Target.Pitch_Angle;
//	    Gimbal_Info.Target.Last_Yaw_Angle = Gimbal_Info.Target.Yaw_Angle;
				
		}
		
	}else if (Gimbal_Info.Gimbal_Mode == Gimbal_WEAK )
	{

		Gimbal_Info.Target.Yaw_Angle = Gimbal_Info.Measure.Yaw_Angle;
		Gimbal_Info.Target.Pitch_Angle = Gimbal_Info.Measure.Pitch_Angle;
	}

	}
	
		Gimbal_Info.Target.Last_Pitch_Angle	=Gimbal_Info.Target.Pitch_Angle  ;
		Gimbal_Info.Target.Last_Yaw_Angle	= Gimbal_Info.Target.Yaw_Angle   ;

	}
	 if(Gimbal_Info.Control_Mode == Gimbal_KeyBoard){
		
		if(Gimbal_Info.Gimbal_Mode == Gimbal_Enable)
		{
			
		Gimbal_Info.Target.Yaw_Angle += -remote_ctrl.mouse.x*0.0015f;
	  Gimbal_Info.Target.Pitch_Angle += remote_ctrl.mouse.y*0.0015f;
			
			if(remote_ctrl.key.set.Q == 1&& Q_FLAG == 0){
			
			Gimbal_Info.Target.Yaw_Angle += 180;
			Q_FLAG =1;
			}else if(remote_ctrl.key.set.Q == 0){
			
			Q_FLAG =0;
			
			}
			
		
		}else if(Gimbal_Info.Gimbal_Mode == Gimbal_Vision){
		

			if(Vision_Info.Distance <= 0 ){
			
		Gimbal_Info.Target.Yaw_Angle = INS_Info.Yaw_Angle;
		Gimbal_Info.Target.Pitch_Angle = INS_Info.Roll_Angle;
		Gimbal_Info.Target.Yaw_Angle += -remote_ctrl.mouse.x*0.0015f;
	  Gimbal_Info.Target.Pitch_Angle += remote_ctrl.mouse.y*0.0015f;		
	  Gimbal_Info.Target.Last_Pitch_Angle	=Gimbal_Info.Target.Pitch_Angle ;
		Gimbal_Info.Target.Last_Yaw_Angle	= Gimbal_Info.Target.Yaw_Angle ;
			
			}else{
		
			Gimbal_Info.Target.Yaw_Angle = Vision_Info.Target_Yaw;
			Gimbal_Info.Target.Pitch_Angle = Vision_Info.Target_Pitch;
//			Gimbal_Info.Target.Last_Pitch_Angle =  Gimbal_Info.Target.Pitch_Angle;
//	    Gimbal_Info.Target.Last_Yaw_Angle = Gimbal_Info.Target.Yaw_Angle;
				
			}
	
		}
	
	}

   Limit_Angle(&Gimbal_Info.Target.Pitch_Angle,28.f,-27.f);


	if (Gimbal_Info.Gimbal_Mode == Gimbal_Enable)
	{

		PID_Calculate(&PID_Pitch[0], Gimbal_Info.Target.Pitch_Angle, INS_Info.Roll_Angle);
		Gimbal_Info.Pitch_Output = PID_Calculate(&PID_Pitch[1], PID_Pitch[0].Output, INS_Info.Gyro[1]);

		PID_Calculate(&PID_Yaw[0], Gimbal_Info.Err, 0);
		Gimbal_Info.Yaw_Output = PID_Calculate(&PID_Yaw[1], PID_Yaw[0].Output , INS_Info.Gyro[2]);
	}
	else if (Gimbal_Info.Gimbal_Mode == Gimbal_Vision)
	{
		
		if(Vision_Info.MiniPC_SendBuf[1] == 0||Vision_Info.MiniPC_SendBuf[1] == 1){

		PID_Calculate(&PID_Vision_Pitch[0], Gimbal_Info.Target.Pitch_Angle, INS_Info.Roll_Angle);

		Gimbal_Info.Pitch_Output = PID_Calculate(&PID_Vision_Pitch[1], PID_Vision_Pitch[0].Output, INS_Info.Gyro[1]);

		PID_Calculate(&PID_Vision_YAW[0], Gimbal_Info.Err, 0);

		Gimbal_Info.Yaw_Output = PID_Calculate(&PID_Vision_YAW[1], PID_Vision_YAW[0].Output , INS_Info.Gyro[2]);
			
		}else{
		
				PID_Calculate(&PID_Vision_Buff_Pitch[0], Gimbal_Info.Target.Pitch_Angle, INS_Info.Roll_Angle);

		Gimbal_Info.Pitch_Output = PID_Calculate(&PID_Vision_Buff_Pitch[1], PID_Vision_Buff_Pitch[0].Output, INS_Info.Gyro[1]);

		PID_Calculate(&PID_Vision_YAW[0], Gimbal_Info.Err, 0);

		Gimbal_Info.Yaw_Output = PID_Calculate(&PID_Vision_YAW[1], PID_Vision_YAW[0].Output , INS_Info.Gyro[2]);
		
		
		}
	}
	else if (Gimbal_Info.Gimbal_Mode == Gimbal_WEAK)
	{

		Gimbal_Info.Yaw_Output = 0;
		Gimbal_Info.Pitch_Output = 0;
		
	}

     if (Gimbal_Info.Target.Yaw_Angle > 180.f)
        Gimbal_Info.Target.Yaw_Angle -= 360.f;
    else if (Gimbal_Info.Target.Yaw_Angle < -180.f)
        Gimbal_Info.Target.Yaw_Angle += 360.f;

	if (remote_ctrl.rc.s[0] == 2|| Gimbal_Info.Gimbal_OutPut == 0||remote_ctrl.rc_lost == 1 )
	{
		
		Gimbal_Info.Target.Pitch_Angle = INS_Info.Roll_Angle;
		Gimbal_Info.Target.Yaw_Angle = INS_Info.Yaw_Angle;

		Gimbal_Info.Pitch_Output = 0;
		Gimbal_Info.Yaw_Output = 0;
		
	}else
    {
        Gimbal_Info.Err = Gimbal_Info.Target.Yaw_Angle - INS_Info.Yaw_Angle;
        if (Gimbal_Info.Err > 180.f)
            Gimbal_Info.Err -= 360.f;
        else if (Gimbal_Info.Err < -180.f)
            Gimbal_Info.Err += 360.f;
    }

}

void Shoot_Mode_Control()
{

	if (remote_ctrl.rc_lost == 0)
	{

		if(Gimbal_Info.Control_Mode == Gimbal_Remote){
		
		if (remote_ctrl.rc.s[0] == 2)
		{

			Gimbal_Info.Shoot_Mode = SHOOT_WEAK;
		}
		else if (remote_ctrl.rc.s[0] == 1)
		{

			Gimbal_Info.Shoot_Mode = SHOOT_VISION;
		}
		else if (remote_ctrl.rc.s[0] == 3)
		{

			Gimbal_Info.Shoot_Mode = SHOOT_Enable;
		}
	  }
		}
	 if(Gimbal_Info.Control_Mode == Gimbal_KeyBoard){
	
		if(remote_ctrl.mouse.press_r == 1) Gimbal_Info.Shoot_Mode =SHOOT_VISION;
			
			else Gimbal_Info.Shoot_Mode = SHOOT_Enable;
	
	
	}
		
	
}

void Shoot_Control()
{
	if (Gimbal_Info.Shoot_Mode != SHOOT_WEAK)
	{

	if(Gimbal_Info.Control_Mode == Gimbal_Remote){


		if (Gimbal_Info.Shoot_Mode == SHOOT_VISION)
		{
	
//			Gimbal_Info.Shoot.Target.ShootSpeed = 6000;
			Gimbal_Info.SendValue[0] = PID_Calculate(&PID_Shoot[0], Gimbal_Info.Shoot.Target.ShootSpeed, SHOOT_Motor[Left].Data.Velocity);
			Gimbal_Info.SendValue[1] = PID_Calculate(&PID_Shoot[1], -Gimbal_Info.Shoot.Target.ShootSpeed, SHOOT_Motor[Right].Data.Velocity);
	
		}
		
		else if (Gimbal_Info.Shoot_Mode == SHOOT_Enable)
		{
		  if(remote_ctrl.rc.ch[4]<-600){
				

			Gimbal_Info.SendValue[0] = PID_Calculate(&PID_Shoot[0], Gimbal_Info.Shoot.Target.ShootSpeed, SHOOT_Motor[Left].Data.Velocity);
			Gimbal_Info.SendValue[1] = PID_Calculate(&PID_Shoot[1], -Gimbal_Info.Shoot.Target.ShootSpeed, SHOOT_Motor[Right].Data.Velocity);
		
			}else{
			
				Gimbal_Info.Shoot_Mode = SHOOT_WEAK;
      
			Gimbal_Info.SendValue[0] = PID_Calculate(&PID_Shoot[0], 0, SHOOT_Motor[Left].Data.Velocity);
			Gimbal_Info.SendValue[1] = PID_Calculate(&PID_Shoot[1],0, SHOOT_Motor[Right].Data.Velocity);
			
			}
		}
	
	}else if(Gimbal_Info.Control_Mode == Gimbal_KeyBoard){
	
	
		if (Gimbal_Info.Shoot_Mode == SHOOT_VISION ||Gimbal_Info.Shoot_Mode == SHOOT_Enable) //µ¯ËÙ¿ØÖÆ
		{
			
		//	Gimbal_Info.Shoot.Target.ShootSpeed = 6200;
    //	Gimbal_Info.Shoot.Target.ShootSpeed = 0;
		
     if(systick % 50 == 0){
			
			if(Gimbal_Info.Shoot.Bullet_Speed != Gimbal_Info.Shoot.Last_Bullet_Speed){
			
			Gimbal_Info.Shoot.Fire_Speed_Offset += SpeedAdapt(Gimbal_Info.Shoot.Bullet_Speed, 22.8f ,23.2f ,12 ,50);
				
			Gimbal_Info.Shoot.Last_Bullet_Speed = Gimbal_Info.Shoot.Bullet_Speed;
				
			Gimbal_Info.Shoot.Target.ShootSpeed += Gimbal_Info.Shoot.Fire_Speed_Offset;
				
			 }
			
			  VAL_LIMIT(	Gimbal_Info.Shoot.Target.ShootSpeed,6210 ,6450 ); 
			
		}
			

	
			Gimbal_Info.SendValue[0] = PID_Calculate(&PID_Shoot[0], Gimbal_Info.Shoot.Target.ShootSpeed, SHOOT_Motor[Left].Data.Velocity);
			Gimbal_Info.SendValue[1] = PID_Calculate(&PID_Shoot[1], -Gimbal_Info.Shoot.Target.ShootSpeed, SHOOT_Motor[Right].Data.Velocity);
	
		}
		
		
		
	}
	
	}else{

		//Gimbal_Info.Shoot.Target.ShootSpeed = 0;
		
		  Gimbal_Info.SendValue[0] = PID_Calculate(&PID_Shoot[0], 0, SHOOT_Motor[Left].Data.Velocity);
			Gimbal_Info.SendValue[1] = PID_Calculate(&PID_Shoot[1],0, SHOOT_Motor[Right].Data.Velocity);
	
		
//		Gimbal_Info.SendValue[0] = 0;
//		Gimbal_Info.SendValue[1] = 0;
		
	}
	
	if(Gimbal_Info.Shoot_Mode == SHOOT_WEAK){
	
		
		Gimbal_Info.SendValue[0] = PID_Calculate(&PID_Shoot[0], 0, SHOOT_Motor[Left].Data.Velocity);
		Gimbal_Info.SendValue[1] = PID_Calculate(&PID_Shoot[1], 0, SHOOT_Motor[Right].Data.Velocity);

	
	}
	
	if(SHOOT_Motor[Left].Data.Velocity>5000 &&SHOOT_Motor[Left].Data.Velocity> -5000){
	
		Gimbal_Info.Shoot_Flag = 1;
	
	}else Gimbal_Info.Shoot_Flag = 0;

	
}

static float SpeedAdapt(float real_S , float min_S, float max_S,float up_num , float down_num)
{
	float res=0;
	static uint8_t SpeedErr_cnt=0;


  if(real_S < min_S && real_S > 8)
    
	 SpeedErr_cnt++;
  
	else if(real_S >= min_S && real_S <= max_S )
	
  	SpeedErr_cnt = 0;
	
  if(SpeedErr_cnt == 1)
  {
    SpeedErr_cnt = 0;
    res += up_num;
  }
  if(real_S > max_S)
    res -= down_num;
  
	return res;
}

