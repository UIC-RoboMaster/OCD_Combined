#include "Control_Task.h"
#include "bsp_can.h"
#include "cmsis_os.h"
#include "Motor.h"
#include "pid.h"
#include "usart.h"
#include "remote_control.h"
#include "math.h"
#include "arm_math.h" 
#include "Bmi088.h" 
#include "Quaternion.h"
#include "bsp_uart.h"
#include "INS_Task.h"
#include "lpf.h"
#include "bsp_rs485.h"
#include "fdcan.h"
#include "RLS.h"
#include "usart.h"
#include "Config.h"
#include "minipc.h"
 #define VAL_LIMIT_t(x,min,max)  do{ \
                                    if ((x) > (max)) {(x) = (max);} \
                                    else if ((x) < (min)) {(x) = (min);} \
                                }while(0U)
float pid_gram_test=2100,pid_gram_test_k;
float vofa_data[5];
float speed_test;
float patrol_flag=1,patrol_pitch=0.05;
float remoteSensitivity[2] = {-0.3}; 
gimbal_Info_Typedef gimbal;
int16_t test,frigger[3];
PID_Info_TypeDef trigger_pid,shoot_frigger[3],pitch_pid[2];
float gimbal_pid_data[5][7]={
[0]={16,0.1,0,0,0,10000},
[1]={16,0.1,0,0,0,10000},
[2]={70,0.08,0,0,1000,17000},
[3]={-120,0,0,0,1000,22000},
};
///////
//108
// -168 -5

void pid_pitchprogram_select(int mode);
TickType_t systick;
void Usart_Justfloat_Transmit(float SendValue1,float SendValue2,float SendValue3);
float last_aim_pitch=0;
float k1=1,k2=1;
void Init();
void Calculate();
void mode ();
void Vofa_JustFloat(float *_data, uint8_t _num);
static float SpeedAdapt(float real_S , float min_S, float max_S,float up_num , float down_num);
void Control_Task(void const * argument)
{
	
   
 Init();
 
 
  for(;;)
  {  
		

		 systick = osKernelSysTick();
    mode();
		Calculate();
		//Usart_Justfloat_Transmit(gimbal.shoot.speed, 22.6f, 23.6f);
		Usart_Justfloat_Transmit(gimbal.shoot.speed_target,Gimbal_MOTOR[1].Data.velocity,gimbal.shoot.speed);
		osDelay(1);
		
  }
 

}



void Init()
{
PID_Init(&shoot_frigger[0],PID_POSITION,gimbal_pid_data[1]);
PID_Init(&shoot_frigger[1],PID_POSITION,gimbal_pid_data[1]);

PID_Init(&pitch_pid[0],PID_POSITION,gimbal_pid_data[2]);
PID_Init(&pitch_pid[1],PID_POSITION,gimbal_pid_data[3]);
gimbal.shoot.speed_target=6100;

}

void mode()
{
if(remote_ctrl.rc.s[0]==3)
{
   if(remote_ctrl.rc.s[1]==3)
   gimbal.mode.symbol=1;
     else
	     if(remote_ctrl.rc.s[1]==1)
	       gimbal.mode.symbol=0;
         else
	         if(remote_ctrl.rc.s[1]==2)
	           gimbal.mode.symbol=3;
			        else
	                gimbal.mode.symbol=0;
}
else
	if(remote_ctrl.rc.s[0]==1)
	  {
			if(remote_ctrl.rc.s[1]==1)
				gimbal.mode.symbol=4;
			else
	   gimbal.mode.symbol=0;
			
	  }
	 else
		  if(remote_ctrl.rc.s[0]==2)
		  {
		if(remote_ctrl.rc.s[1]==3)
			   gimbal.mode.symbol=0;
		   else
		   gimbal.mode.symbol=0;
		  }
      else
       {

        gimbal.mode.symbol=0;

       }



if(remote_ctrl.rc_lost==1)
{
        gimbal.mode.symbol=0;
}


}
float test_speed[2]={4,10.5};
float pitchadd=0.1;
float pitch_sum=0;
float zero_pitch=-3.3;
void Calculate()
{
if(gimbal.mode.symbol==1)
{


//	if((Gimbal_MOTOR[2].Data.angle<13)&&(Gimbal_MOTOR[2].Data.angle>-15))
//	{
//	
// gimbal.pitch.target-=((float)((remote_ctrl.rc.ch[1]/660.f)*remoteSensitivity[0]));	
//	
//	
//	}	
//	else
//		if((Gimbal_MOTOR[2].Data.angle>13))
//		{
//		
//			
//		gimbal.pitch.target+=5;
//		
//		
//		}
//	else
//		if((Gimbal_MOTOR[2].Data.angle<-15))
//		{
//		
//		gimbal.pitch.target-=5;
//		
//		
//		}
gimbal.pitch.target-=((float)((remote_ctrl.rc.ch[1]/660.f)*remoteSensitivity[0]));	
	VAL_LIMIT_t(gimbal.pitch.target,-8,30);
	if(systick%121==0){
		
if (gimbal.shoot.speed != gimbal.shoot.speed_last){
  gimbal.shoot.Fire_Speed_Offset += SpeedAdapt(gimbal.shoot.speed, 23.0f, 23.0f,test_speed[0], test_speed[1]);
gimbal.shoot.speed_target+=gimbal.shoot.Fire_Speed_Offset;
}
 else
 {
 gimbal.shoot.Fire_Speed_Offset =0;
 
 
 }
  gimbal.shoot.speed_last = gimbal.shoot.speed;
}
	VAL_LIMIT_t(gimbal.shoot.speed_target,5900,6500);
	

	if(remote_ctrl.rc.ch[4]!=0){
	gimbal.shoot.target[0]=gimbal.shoot.speed_target;
  gimbal.shoot.target[1]=gimbal.shoot.speed_target;
	}
		else{
gimbal.shoot.target[0]=0;
gimbal.shoot.target[1]=0;
		}

	
pid_pitchprogram_select(Normal);		
}



else
	if(gimbal.mode.symbol==3)
	{
    if((Auto_aim.distance!=-1)&&(Auto_aim.distance!=0))
		    gimbal.pitch.target=(Auto_aim.Pitch);
		else
			if(Auto_aim.distance==-1||Auto_aim.distance==0)
		gimbal.pitch.target=last_aim_pitch;
		
		
    
		 if((Auto_aim.distance!=-1)&&(Auto_aim.distance!=0))
		    last_aim_pitch=gimbal.pitch.target;
		
	if(systick%121==0){
		
if (gimbal.shoot.speed != gimbal.shoot.speed_last){
  gimbal.shoot.Fire_Speed_Offset += SpeedAdapt(gimbal.shoot.speed, 23.0f, 23.0f,test_speed[0], test_speed[1]);
gimbal.shoot.speed_target+=gimbal.shoot.Fire_Speed_Offset;
}
 else
 {
 gimbal.shoot.Fire_Speed_Offset =0;
 
 
 }
  gimbal.shoot.speed_last = gimbal.shoot.speed;
}
	VAL_LIMIT_t(gimbal.shoot.speed_target,5900,6500);
	//	 gimbal.shoot.speed_target=6700;
	gimbal.shoot.target[0]=gimbal.shoot.speed_target;
  gimbal.shoot.target[1]=gimbal.shoot.speed_target;

//gimbal.pitch.target-=((float)((remote_ctrl.rc.ch[1]/660.f)*remoteSensitivity[0]));	
//VAL_LIMIT_t(gimbal.pitch.target,-19,23);
pid_pitchprogram_select(Auto_aim_pitch);
	}
	
	else
	if(gimbal.mode.symbol==4)
	{
			
			if(systick%121==0){
		
if (gimbal.shoot.speed != gimbal.shoot.speed_last){
  gimbal.shoot.Fire_Speed_Offset += SpeedAdapt(gimbal.shoot.speed, 23.0f, 23.0f,test_speed[0], test_speed[1]);
gimbal.shoot.speed_target+=gimbal.shoot.Fire_Speed_Offset;
}
 else
 {
 gimbal.shoot.Fire_Speed_Offset =0;
 
 
 }
  gimbal.shoot.speed_last = gimbal.shoot.speed;
}
	VAL_LIMIT_t(gimbal.shoot.speed_target,5900,6500);
	
			
	gimbal.shoot.target[0]=0;
  gimbal.shoot.target[1]=0;
	if(Auto_aim.distance!=-1&&Auto_aim.distance!=0)
		
{
	gimbal.pitch.target=(Auto_aim.Pitch);
}
else
		if(Auto_aim.distance==-1||Auto_aim.distance==0)
		{
			
		    gimbal.pitch.target=last_aim_pitch;
				gimbal.pitch.target=zero_pitch+pitch_sum;
   		if(gimbal.pitch.target>4)
			{
			pitchadd=-0.1;
			}
			if(gimbal.pitch.target<-14)
			{
			
			pitchadd=0.1;
			}
			pitch_sum+=pitchadd;
		
	
	  }
pid_pitchprogram_select(Auto_aim_pitch);
		
		
		
 }
	
	
	
	
	
else
{
gimbal.shoot.target[0]=0;
gimbal.shoot.target[1]=0;

}
	
	
pid_gram_test_k=(gimbal.pitch.target-last_aim_pitch)*pid_gram_test;
if(gimbal.mode.symbol!=3)
	pid_gram_test_k=0;


         f_PID_Calculate(&pitch_pid[0],gimbal.pitch.target,INS_Info.Pitch_Angle);
	       gimbal.pitch.output=f_PID_Calculate(&pitch_pid[1],pitch_pid[0].Output,INS_Info.Pitch_Gyro)+pid_gram_test_k;
			   gimbal.shoot.output[0]=f_PID_Calculate(&shoot_frigger[0],-gimbal.shoot.target[0],Gimbal_MOTOR[0].Data.velocity);
			   gimbal.shoot.output[1]=f_PID_Calculate(&shoot_frigger[1],gimbal.shoot.target[1],Gimbal_MOTOR[1].Data.velocity);
          
if(gimbal.mode.symbol==0)
{

gimbal.shoot.speed_last=0;
gimbal.pitch.output=0;
gimbal.shoot.Fire_Speed_Offset=0;
//gimbal.shoot.speed_target=0;	
}


}


static float SpeedAdapt(float real_S , float min_S, float max_S,float up_num , float down_num)
{
	float res=0;
	static uint8_t SpeedErr_cnt=0;


  if(real_S < min_S && real_S > 14)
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





void Usart_Justfloat_Transmit(float SendValue1,float SendValue2,float SendValue3){

	 uint8_t Tx_Buf[16];
 uint8_t *SendValue1_Pointer,*SendValue2_Pointer,*SendValue3_Pointer;

 SendValue1_Pointer = (uint8_t *)&SendValue1;
 SendValue2_Pointer = (uint8_t *)&SendValue2;
 SendValue3_Pointer = (uint8_t *)&SendValue3;

	
 Tx_Buf[0] =  *SendValue1_Pointer;
 Tx_Buf[1] =  *(SendValue1_Pointer + 1);
 Tx_Buf[2] =  *(SendValue1_Pointer + 2);
 Tx_Buf[3] =  *(SendValue1_Pointer + 3);
 Tx_Buf[4] =  *SendValue2_Pointer;
 Tx_Buf[5] =  *(SendValue2_Pointer + 1);
 Tx_Buf[6] =  *(SendValue2_Pointer + 2);
 Tx_Buf[7] =  *(SendValue2_Pointer + 3);
 Tx_Buf[8] =  *SendValue3_Pointer;
 Tx_Buf[9] =  *(SendValue3_Pointer + 1);
 Tx_Buf[10] = *(SendValue3_Pointer + 2);
 Tx_Buf[11] = *(SendValue3_Pointer + 3);
 Tx_Buf[12] =  0x00;
 Tx_Buf[13] =  0x00;
 Tx_Buf[14] =  0x80;
 Tx_Buf[15] =  0x7F;
 HAL_UART_Transmit(&huart10,Tx_Buf,sizeof(Tx_Buf),10);
	
}


void pid_pitchprogram_select(int mode)
{
   if(mode==Auto_aim_pitch)
	 {  
	 pitch_pid[0].param.kp=100;
	 pitch_pid[0].param.ki=0;
	 pitch_pid[0].param.kd=10;
	 pitch_pid[0].param.Deadband=0;
	 pitch_pid[0].param.limitIntegral=2;
	 pitch_pid[0].param.limitOutput=22000;
		 
	 pitch_pid[1].param.kp=-180;
	 pitch_pid[1].param.ki=0;
	 pitch_pid[1].param.kd=50;
	 pitch_pid[1].param.Deadband=0;
	 pitch_pid[1].param.limitIntegral=2;
	 pitch_pid[1].param.limitOutput=22000;		 
		 
		 
		 
	 }

else
	if(mode==Normal)
	{

	
	 pitch_pid[0].param.kp=70;
	 pitch_pid[0].param.ki=0.008;
	 pitch_pid[0].param.kd=0;
	 pitch_pid[0].param.Deadband=0;
	 pitch_pid[0].param.limitIntegral=1000;
	 pitch_pid[0].param.limitOutput=17000;
		 
	 pitch_pid[1].param.kp=-120;
	 pitch_pid[1].param.ki=0;
	 pitch_pid[1].param.kd=0;
	 pitch_pid[1].param.Deadband=0;
	 pitch_pid[1].param.limitIntegral=1000;
	 pitch_pid[1].param.limitOutput=22000;		 
	
	
	
	
	
	}






}






















