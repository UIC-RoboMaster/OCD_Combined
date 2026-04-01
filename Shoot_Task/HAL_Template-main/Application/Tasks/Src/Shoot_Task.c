#include "cmsis_os.h"
#include "Shoot_Task.h"
#include "pid.h"
#include "remote_control.h"

float x,y,z;
float  Stuck_Time=2.5; 

float 
  
Shoot_Speed[3]={5500,6000,7000},

Shoot_Pid_Para[][6] = {
    [Shoot] =        {20,   0.1f,   0, 0, 2000, 12000},       
    [TOGGLE_Angle] = {200, 0.3f,   0, 0, 2000, 20000},//²¦µ¯gangle 
    [TOGGLE_Speed] = {20, 0.1f,   0, 0, 2000, 12000},     //²¦µ¯speed
//    [5] = {10, 0,   0, 0, 2000, 12000},     
};
PID_Info_TypeDef Shoot_Pid[6];
Shoot_Info_Typedef Shoot_Info ;

static void Shoot_Pid_Init(void);
static void Mode_Judgme(void);
static void Shoot_ON(void);
static void Shoot_OFF(void);
//static void Shoot_TX(void );
static void Fire_judge(void );

void Shoot_Task(void const * argument)
{
  /* USER CODE BEGIN Shoot_Task */
  /* Infinite loop */
    Shoot_Pid_Init();
    for(;;)
  {
      
                  Mode_Judgme ();
      if(Shoot_Info.Mode==0)
          Shoot_OFF();
      else if(Shoot_Info.Mode==1)
       {   
           Fire_judge();
           Shoot_ON();
        }
//                  Shoot_TX( );
      
      
      
      
    osDelay(1);
  }
  /* USER CODE END Shoot_Task */
}




 void Shoot_Pid_Init(void)
{

                        PID_Init(&Shoot_Pid[SL], 	PID_POSITION, Shoot_Pid_Para[Shoot]);  
                    	PID_Init(&Shoot_Pid[SR],    PID_POSITION, Shoot_Pid_Para[Shoot]);
                       	PID_Init(&Shoot_Pid[Toggle_Angle],    PID_POSITION, Shoot_Pid_Para[TOGGLE_Angle]);	
                        PID_Init(&Shoot_Pid[Toggle_Speed],	  PID_POSITION, Shoot_Pid_Para[TOGGLE_Speed]);
                    //  PID_Init(&Chassis_Pid[5],	PID_VELOCITY , Chassis_Pid_Para[5]);
                    //	Shoot_Info.Fire.State=1;
}

void Mode_Judgme(void)
{ 
    switch(remote_ctrl.rc.s[1])
        {       case 1:
    {           Shoot_Info.Mode=1;
                switch (remote_ctrl.rc.s[0])
                {
                case 2:
                {
                      Shoot_Info.Speed=Shoot_Speed [0];
                }
                break;

                case 3:
                {
                    Shoot_Info.Speed=Shoot_Speed [1];
                }
                break;


                case 1:
                {
                Shoot_Info.Speed=Shoot_Speed [2];
                }
                break;

                }
       }break;
                case 3:
      {
      
               switch (remote_ctrl.rc.s[0])
                {
                case 2:
                {
                      Shoot_Info.Mode=0;
                }
                break;

                case 3:
                {   Shoot_Info.Mode=1;
                    Shoot_Info.Speed=Shoot_Speed [1];
                }
                break;


                case 1:
                {   Shoot_Info.Mode=1;
                    Shoot_Info.Speed=Shoot_Speed [1];
                }
                break;

                }
      
      
      }break;
       case 2:
       {
       Shoot_Info.Mode=0;
       }break;
        }
		if(remote_ctrl.rc_lost==1)
			Shoot_Info.Mode=0;
			
}

void Fire_judge(void )
{
if((remote_ctrl.rc.ch[4]!=0)&&(Shoot_Info.Fire.State==1))
{   Shoot_Info.Fire.Angle-=159.05f;
    Shoot_Info.Fire.State=0;
//    Shoot_Info.Fire.Reload=0;
    Shoot_Info.Fire.Time=HAL_GetTick()*1e-3;
}
if (SHOOT_Motor[Toggle].Data.angle<(Shoot_Info.Fire.Angle+10.f))
    {Shoot_Info.Fire.State=1;
//     Shoot_Info.Fire.Reload=0;
		}
else if((HAL_GetTick()*1e-3)-Shoot_Info.Fire.Time>Stuck_Time)
    {
//		Shoot_Info.Fire.Reload=1;
     Shoot_Info.Fire.Angle+=159.05f;}
		
//    if(Shoot_Info.Fire.Reload==1&&(SHOOT_Motor[Toggle].Data.angle>Shoot_Info.Fire.Angle-10))
//    {Shoot_Info.Fire.Angle-=158.f;
//    Shoot_Info.Fire.Time=HAL_GetTick()*1e-3;}
//x=SHOOT_Motor[Toggle].Data.angle;

}

 void Shoot_ON(void)
{
               
                Shoot_Info.Output[SL]  = f_PID_Calculate(&Shoot_Pid[SL],-Shoot_Info.Speed,SHOOT_Motor[SL].Data.velocity);
                Shoot_Info.Output[SR]  = f_PID_Calculate(&Shoot_Pid[SR], Shoot_Info.Speed,SHOOT_Motor[SR].Data.velocity);
                f_PID_Calculate(&Shoot_Pid[Toggle_Angle], Shoot_Info.Fire.Angle,SHOOT_Motor[Toggle].Data.angle);
                Shoot_Info.Output[Toggle]  = f_PID_Calculate(&Shoot_Pid[Toggle_Speed],Shoot_Pid[Toggle_Angle].Output,SHOOT_Motor[Toggle].Data.velocity);

	x=SHOOT_Motor[0].Data.velocity ;
	y=SHOOT_Motor[1].Data.velocity ;
	z=SHOOT_Motor[Toggle].Data.velocity;
//	Shoot_Info.Output[SL]  = 0;//f_PID_Calculate(&Shoot_Pid[SL], 0, SHOOT_Motor[SL].Data.velocity);
//                Shoot_Info.Output[SR]  = 0;//f_PID_Calculate(&Shoot_Pid[SR], 0, SHOOT_Motor[SR].Data.velocity);
//				Shoot_Info.Output[Toggle]=0;  
	
}
void Shoot_OFF(void)
{
				Shoot_Info.Output[SL]  = f_PID_Calculate(&Shoot_Pid[SL], 0, SHOOT_Motor[SL].Data.velocity);
                Shoot_Info.Output[SR]  = f_PID_Calculate(&Shoot_Pid[SR], 0, SHOOT_Motor[SR].Data.velocity);
				Shoot_Info.Output[Toggle]=0;  
	
	x=SHOOT_Motor[SL].Data.velocity ;
	y=SHOOT_Motor[SR].Data.velocity ;
	z=SHOOT_Motor[Toggle].Data.velocity;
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
