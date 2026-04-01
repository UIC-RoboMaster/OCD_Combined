#include "cmsis_os.h"
#include "Shoot_Task.h"
#include "pid.h"
#include "remote_control.h"
#include "System_Task.h"
#include "Vision_Task.h"
#include "Gimbal_Task.h"

float x,y,z;
float  Stuck_Time=1.2; 
float Shoot_Speed[11]={4500,4600,4700,4800,4900,5000,5100,5200,5300,5400,5500};//speed[5] 为中  摩擦轮转速
int Shoot_GetTick;
float  Shoot_tim;

float 
Shoot_Pid_Para[][6] = {
    [Shoot] = {24  ,  0.2f,  0.3f, 0, 2000, 14000},   
//    [Shoot_H] = {24  ,  0.2f,  0.3f, 0, 2000, 13000},                   
//    [Shoot3] = {20,   0.1f,   0, 0, 2000, 12000},             
    [Toggle_Angle] = {100, 0.f,   0, 0, 2000,  3600},//拨弹gangle 
    [Toggle_Speed] = {22,  0.f,   0, 0,  2000, 14000},     //拨弹speed
//    [5] = {0, 0,   0, 0, 2000, 12000},     
};
PID_Info_TypeDef Shoot_Pid[5];
Shoot_Info_Typedef Shoot_Info ;

static void Shoot_Pid_Init(void);
static void Shoot_ON(void);
static void Shoot_Standby (void);
static void Shoot_OFF(void);
static void Fire_judge(void );

void Shoot_Task(void const * argument)
{
  /* USER CODE BEGIN Shoot_Task */
  /* Infinite loop */
    Shoot_Pid_Init();
	TickType_t systick = 0;
	systick = osKernelSysTick();

    for(;;)
  {
      
     
	   switch(Shoot_Info.Mode)
	   {
	   
		   case 0:
		   {
			   Shoot_OFF();
		   }break;
		   case 1:
		   {
		       Shoot_Standby ();
		   
		   }break;
		   case 2:
		   {
			   Fire_judge();
			   Shoot_ON();
		   }break;
	   }
	   		Shoot_tim=1000.f/(HAL_GetTick()-Shoot_GetTick);
		Shoot_GetTick=HAL_GetTick();

	   
	   
        osDelayUntil(&systick,1);
  }
  /* USER CODE END Shoot_Task */
}




 void Shoot_Pid_Init(void)
{

	PID_Init(&Shoot_Pid[0], 	PID_POSITION, Shoot_Pid_Para[Shoot]);  
	PID_Init(&Shoot_Pid[1],    PID_POSITION, Shoot_Pid_Para[Shoot]);	
	PID_Init(&Shoot_Pid[2], 	PID_POSITION, Shoot_Pid_Para[Shoot]);	
	PID_Init(&Shoot_Pid[3],  PID_POSITION, Shoot_Pid_Para[Toggle_Angle]);	
	PID_Init(&Shoot_Pid[4],  PID_POSITION, Shoot_Pid_Para[Toggle_Speed]);

	HAL_GPIO_WritePin(GPIOC,GPIO_PIN_8,GPIO_PIN_SET);
	Shoot_Info.Fire.State=1;
	Shoot_Info.Fire.Change_Speed=5;
	//Shoot_Info.Speed=Shoot_Speed[Shoot_Info.Fire.Change_Speed];
	Shoot_Info.Fire.Oveerlock.Trigger_Time=0.3f;

}


void Fire_judge(void )//火控部分  有比较多的互锁关系   注意甄别
{
					if(MOUSE_PRESSED_LEFT&&Flag.press_l&&(Gimbal_Info.Mode!=AUTO)&&!Shoot_Info.Fire.Reset)
				{
					Trigger.press_l=1;
					Flag.press_l=0;
				}
				else if(!MOUSE_PRESSED_LEFT)
				{	Flag.press_l=1;
					Trigger.press_l=0;
				}
	/*------------------------发弹触发----------------------------------------------*/	

if(((((remote_ctrl.rc.ch[4]!=0)||(Trigger.press_l))&&(Gimbal_Info.Mode!=AUTO))
	||((Gimbal_Info.Mode==AUTO)&&(Vision_Info.target_Yaw)&&Vision_Info.IF_Fire_Accept&&((remote_ctrl.rc.ch[4]!=0)||(MOUSE_PRESSED_LEFT))&&Shoot_Info.Fire.Auto_Reset>=2000))
	&&(Comm_Info.Gimbal.Heat>=105)
	&&(Shoot_Info.Fire.State==1)
	&&(Shoot_Info.Fire.Reload==1))
{   Shoot_Info.Fire.Angle-=159.04064125f;//别问我为什么拨弹盘的角度数据这么抽象   因为改过减速比并且不知道具体数据
	Trigger.press_l=0;
    Shoot_Info.Fire.State=0;
    Shoot_Info.Fire.Reload=0;
    Shoot_Info.Fire.Time=HAL_GetTick()*1e-3;
	Shoot_Info.Fire.Auto_Reset=0;
}
if (SHOOT_Motor[Toggle].Data.angle<(Shoot_Info.Fire.Angle+10.f))//发弹成功
    {Shoot_Info.Fire.State=1;
	}
else if(((HAL_GetTick()*1e-3)-Shoot_Info.Fire.Time>Stuck_Time)&&!Shoot_Info.Fire.Oveerlock.State)//发弹失败  并回退
    {
		Shoot_Info.Fire.State=0;
//		Shoot_Info.Fire.Reload=1;
		
     Shoot_Info.Fire.Angle+=159.04064125f;
	}
	
if (remote_ctrl.rc.ch[4]==0)
	{
	Shoot_Info.Fire.Reload=1;
	}
	
	Shoot_Info.Fire.Auto_Reset++;
	
	if(KeyBoard_C&&Flag.C)//修改摩擦轮转速
	{
		Shoot_Info.Fire.Change_Speed-=1;
		//Shoot_Info.Speed=Shoot_Speed[Shoot_Info.Fire.Change_Speed];
		Flag.C=0;
	}
	else if(!KeyBoard_C)
	{	Flag.C=1;
		
	}
	
	
	if(KeyBoard_V&&Flag.V)
	{
		Shoot_Info.Fire.Change_Speed+=1;
		//Shoot_Info.Speed=Shoot_Speed[Shoot_Info.Fire.Change_Speed];
		Flag.V=0;
	}
	else if(!KeyBoard_V)
	{	Flag.V=1;
		
	}
	
	VAL_LIMIT(Shoot_Info.Fire.Change_Speed,0,10);
	Shoot_Info.Speed=Shoot_Speed[Shoot_Info.Fire.Change_Speed];
	
	
	if((abs(SHOOT_Motor[S1].Data.current)+abs(SHOOT_Motor[S2].Data.current))>=18000)//摩擦轮堵转判断
	{
		if((HAL_GetTick()*1e-3-Shoot_Info.Fire.Struck.Time)>=0.5f)
		Shoot_Info.Fire.Struck.State=1;
		else 
		Shoot_Info.Fire.Struck.State=1;
	}
	else 
	{Shoot_Info.Fire.Struck.State=0;
	Shoot_Info.Fire.Struck.Time=HAL_GetTick()*1e-3;
	}
	
	
		if(KeyBoard_B&&Flag.B)//摩擦轮堵转后手动排障
	{
		if(Shoot_Info.Fire.Struck.State==1&&Shoot_Info.Fire.Reset==0)
		{Shoot_Info.Fire.Reset=1;
		Shoot_Info.Fire.Angle+=159.04064125f;
		}
		else 
			Shoot_Info.Fire.Reset=0;
		Flag.B=0;
	}
	else if(!KeyBoard_B)
	{	Flag.B=1;
		
	}
	
	
	if(Shoot_Info.Fire.Reset==1)
	{
	Shoot_Info.Speed=-500;
	//Shoot_Info.Fire.Angle+=159.04064125f;
	}
	
					if(MOUSE_PRESSED_LEFT)
				{
					if((HAL_GetTick()*1e-3-Shoot_Info.Fire.Oveerlock.Time_Start)>=Shoot_Info.Fire.Oveerlock.Trigger_Time)//自爆模式预触发  多重保险  避免误触寄寄
					{
						
						
//					Shoot_Info.Fire.Oveerlock.State=1;
//						if(KeyBoard_G&&Flag.G)
//						{
//						Shoot_Info.Fire.Oveerlock.State=2;
//						Shoot_Info.Fire.Angle-=159.04064125f*15;
//						Flag.G=0;
//						}
//						else if(!KeyBoard_G)
//						{
//						Flag.G=1;
//						}
						
					Shoot_Info.Fire.Oveerlock.State=1;
						if(MOUSE_Z_MOVE_SPEED)//自爆触发  哥们不活了  你基地也别想要了  爆他丫的
						{
						Shoot_Info.Fire.Oveerlock.State=2;
						Shoot_Info.Fire.Angle-=159.04064125f*15;
						
						}
							
							
					}
				}
				else if(!MOUSE_PRESSED_LEFT)
				{	
					Shoot_Info.Fire.Oveerlock.Time_Start=HAL_GetTick()*1e-3;
					Shoot_Info.Fire.Oveerlock.State=0;
				}


	
	
}

 void Shoot_ON(void)//可开火状态
{

                Shoot_Info.Output[S1]  = f_PID_Calculate(&Shoot_Pid[0],-Shoot_Info.Speed,SHOOT_Motor[S1].Data.velocity);
                Shoot_Info.Output[S2]  = f_PID_Calculate(&Shoot_Pid[1], Shoot_Info.Speed,SHOOT_Motor[S2].Data.velocity);
                Shoot_Info.Output[S3]  = f_PID_Calculate(&Shoot_Pid[2],-Shoot_Info.Speed,SHOOT_Motor[S3].Data.velocity);
	
                f_PID_Calculate(&Shoot_Pid[3], Shoot_Info.Fire.Angle,SHOOT_Motor[Toggle].Data.angle);
//				if(Shoot_Info.Fire.Erupt==1)
//				Shoot_Pid[3].Output=2400;
                Shoot_Info.Output[Toggle]  = f_PID_Calculate(&Shoot_Pid[4],Shoot_Pid[3].Output,SHOOT_Motor[Toggle].Data.velocity);

//	x=  SHOOT_Motor[Shoot1].Data.velocity ;
//	y=	SHOOT_Motor[Shoot2].Data.velocity;
//	z=  SHOOT_Motor[Shoot3].Data.velocity;
}

void Shoot_Standby (void)//待开火    此时摩擦轮关闭  拨弹盘自锁
{
				Shoot_Info.Output[S1]  = f_PID_Calculate(&Shoot_Pid[0], 0, SHOOT_Motor[S1].Data.velocity);
                Shoot_Info.Output[S2]  = f_PID_Calculate(&Shoot_Pid[1], 0, SHOOT_Motor[S2].Data.velocity);
                Shoot_Info.Output[S3]  = f_PID_Calculate(&Shoot_Pid[2], 0, SHOOT_Motor[S3].Data.velocity);
                f_PID_Calculate(&Shoot_Pid[3], Shoot_Info.Fire.Angle,SHOOT_Motor[Toggle].Data.angle);
                Shoot_Info.Output[Toggle]  = f_PID_Calculate(&Shoot_Pid[4],Shoot_Pid[3].Output,SHOOT_Motor[Toggle].Data.velocity);
}
void Shoot_OFF(void)//失能  拨弹盘随便扒拉 用于调整位置
{
				Shoot_Info.Output[S1]  = f_PID_Calculate(&Shoot_Pid[0], 0, SHOOT_Motor[S1].Data.velocity);
                Shoot_Info.Output[S2]  = f_PID_Calculate(&Shoot_Pid[1], 0, SHOOT_Motor[S2].Data.velocity);
                Shoot_Info.Output[S3]  = f_PID_Calculate(&Shoot_Pid[2], 0, SHOOT_Motor[S3].Data.velocity);
				Shoot_Info.Fire.Angle=SHOOT_Motor[Toggle].Data.angle;
				Shoot_Info.Output[Toggle]=0;
				Shoot_Info.Fire.State=1;	
}


// void Shoot_TX(void )
//{

////            Shoot_Info.TX[0]=(uint8_t)(Shoot_Info.Output[S1]>>8);
////            Shoot_Info.TX[1]=(uint8_t)(Shoot_Info.Output[S1]);
////            Shoot_Info.TX[2]=(uint8_t)(Shoot_Info.Output[S2]>>8);
////            Shoot_Info.TX[3]=(uint8_t)(Shoot_Info.Output[S2]);
////            Shoot_Info.TX[4]=(uint8_t)(Shoot_Info.Output[S3]>>8);
////            Shoot_Info.TX[5]=(uint8_t)(Shoot_Info.Output[S3]);
////            USER_CAN_TxMessage(CAN1,0X200,Shoot_Info.TX,8);
//    
////        
////            Shoot_Info.TX[6]=(uint8_t)(Shoot_Info.Output[Toggle]>>8);
////            Shoot_Info.TX[7]=(uint8_t)(Shoot_Info.Output[Toggle]);
////            USER_CAN_TxMessage(CAN2,0X1ff,Shoot_Info.TX,8);

//}
