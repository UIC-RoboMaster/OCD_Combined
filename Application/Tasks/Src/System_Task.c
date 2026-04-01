#include "System_Task.h"
#include "cmsis_os.h"
#include "Shoot_Task.h"
#include "Gimbal_Task.h"
#include "bsp_uart.h"
#include "Vision_Task.h"


CanTX_Info_Typedef CAN2_200_Info;
CanTX_Info_Typedef CAN1_1ff_Info;
CanTX_Info_Typedef CAN2_01_Info;
CanTX_Info_Typedef CAN1_110_Info;
CanTX_Info_Typedef CAN1_300_Info;

int System_GetTick;float  System_tim;


Comm_Iifo_Typedef Comm_Info;

static void Mode_Judgme(void);
static void CanTX(void );
static void Comm(void );
static void Serial(void);


void System_Task(void const * argument)
{
  /* USER CODE BEGIN System_Task */
  /* Infinite loop */
	
	Comm_Info.Gimbal.StdId=0x120;
	TickType_t systick = 0;
	systick = osKernelSysTick();

  for(;;)
  {
			Mode_Judgme();
			 Comm();
			 Serial();

			 CanTX();	
	  		//System_tim=1000.f/(HAL_GetTick()-System_GetTick);
		//System_GetTick=HAL_GetTick();

			  
    osDelayUntil(&systick,1);
  }
  /* USER CODE END System_Task */
}


void Mode_Judgme(void)//模式判断  主要为遥控器部分
{ 
    switch(remote_ctrl.rc.s[1])
        {       case 1:
				{           Shoot_Info.Mode=2;
					switch (remote_ctrl.rc.s[0])
						{
							case 2:
							{
								 //Shoot_Info.Speed=Shoot_Speed [0];
								 Gimbal_Info.Mode=ON;
								 Comm_Info.Chassis.Mode=Lock;
							}
							break;

							case 3:
							{
								//Shoot_Info.Speed=Shoot_Speed [0];
								Gimbal_Info.Mode=ON;
								Comm_Info.Chassis.Mode=Follow;

							}
							break;


							case 1:
							{
								//Shoot_Info.Speed=Shoot_Speed [0];
								Gimbal_Info.Mode=AUTO;
							
							Comm_Info.Chassis.Mode=Lock;
							
//							if(KeyBoard_X)
//							Shoot_Info.Speed=Shoot_Speed [0];
//							else if(KeyBoard_C)
//							Shoot_Info.Speed=Shoot_Speed [1];
							
							}break;

						}
					}break;
				
                case 3:
				{
					Gimbal_Info.Mode=ON;
					
				   switch (remote_ctrl.rc.s[0])
					{
						case 2:
						{
							  Shoot_Info.Mode=2;
							  Comm_Info.Chassis.Mode=Follow;
						}
						break;

						case 3:
						{   Shoot_Info.Mode=1;
							//Shoot_Info.Speed=Shoot_Speed [0];
							Comm_Info.Chassis.Mode=Follow;
							
						}
						break;


						case 1:
						{   Shoot_Info.Mode=2;
							//Shoot_Info.Speed=Shoot_Speed [0];
							Comm_Info.Chassis.Mode=Spin;
							
						}
						break;

					}
					
									//Shoot_Info.Fire.Change=1;

      
				}break;
				case 2:
				{
				Shoot_Info.Mode=0;
				//Shoot_Info.Fire.Change=1;
				Gimbal_Info.Mode=OFF;
				Comm_Info.Chassis.Mode=Disable;
				Comm_Info.Chassis.Mode_Change=0;
				}break;
        }
		if((Gimbal_Info.Mode)&&(MOUSE_PRESSED_RIGHT))//自瞄模式
			Gimbal_Info.Mode=AUTO;
		
		if(remote_ctrl.rc_lost==1)//遥控器丢失直接泄力  避免疯车  谁不写我杀谁   别学某些别的电控
		{
			Shoot_Info.Mode=0;
			//Shoot_Info.Fire.Change=1;
			Gimbal_Info.Mode=OFF;
			Comm_Info.Chassis.Mode=Disable;

		}

			
}

void Comm(void )//通信相关部分  主要板间通讯
	
{
		if(KeyBoard_F&&Flag.F)
	{
		if(Comm_Info.Chassis.Mode_Change==0)
		Comm_Info.Chassis.Mode_Change=1;
		else Comm_Info.Chassis.Mode_Change=0;
		Flag.F=0;
	}
	else if(!KeyBoard_F)
		Flag.F=1;

	//模式切换 地盘的跟随和锁定
	
		if(Comm_Info.Chassis.Mode==Follow)
		{
			Comm_Info.Chassis.Mode_Change?(Comm_Info.Chassis.Mode=Lock):(Comm_Info.Chassis.Mode=Follow);
		}
		else if (Comm_Info.Chassis.Mode==Lock)
		{
			Comm_Info.Chassis.Mode_Change?(Comm_Info.Chassis.Mode=Follow):(Comm_Info.Chassis.Mode=Lock);
		}
	
	
		
		if((KeyBoard_SHIFT)&&(Comm_Info.Chassis.Mode))//小陀螺
			Comm_Info.Chassis.Mode=Spin;
		else ;
		
	

	(KeyBoard_CTRL)?(Comm_Info.Chassis.power=1):(Comm_Info.Chassis.power=0);//超级电容  开  关
	
		Shoot_Info.Mode==Fire_ON?Comm_Info.Chassis.Fire_Open=1:(Comm_Info.Chassis.Fire_Open=0);
		
	Comm_Info.Chassis.Move.Vx =remote_ctrl.rc.ch[2]+(remote_ctrl.key.set.D-remote_ctrl.key.set.A)*660;
	Comm_Info.Chassis.Move.Vy=remote_ctrl.rc.ch[3]+(remote_ctrl.key.set.W-remote_ctrl.key.set.S)*660;
	Comm_Info.Chassis.Pitch_Angle= ((INS_Info.rol_angle+15.f)*1310-32767);
	Comm_Info.Chassis.Shoot_Speed_Reset=Shoot_Info.Fire.Change_Speed;
	if(Shoot_Info.Fire.Reset==1)
	 Comm_Info.Chassis.Shoot_Speed_Reset=15;
	if(Shoot_Info.Fire.Reset==1)
	 Comm_Info.Chassis.Shoot_Speed_Reset=15;
	Comm_Info.Chassis.Output [0]=(int16_t)
								(
								((uint8_t)(Comm_Info.Chassis.Mode)<<6
								|(uint8_t)(Comm_Info.Chassis.power)<<5
								|(uint8_t)(MiniPC_ReceivePacket.id)<<2
								|(uint8_t)(MiniPC_ReceivePacket.tracking)<<1
								|(uint8_t)(Shoot_Info.Fire.Struck.State))<<8
								)
		
								|(int16_t)
								((uint8_t)(Comm_Info.Chassis.Fire_Open)<<7
								 |(uint8_t)(Comm_Info.Chassis.Shoot_Speed_Reset)<<3
								 |(uint8_t)(Shoot_Info.Fire.Oveerlock.State)<<1);
		
	Comm_Info.Chassis.Output[1]=Comm_Info.Chassis.Move.Vx;
	Comm_Info.Chassis.Output[2]=Comm_Info.Chassis.Move.Vy;
	Comm_Info.Chassis.Output[3]=Comm_Info.Chassis.Pitch_Angle;
	
	
	
	
	Comm_Info.Gimbal.survive=(uint8_t)(Comm_Info.Gimbal.Input[0]>>8);
	Comm_Info.Gimbal.Heat=(uint8_t)(Comm_Info.Gimbal.Input[0]);
	Comm_Info.Gimbal.Feedforward=Comm_Info.Gimbal.Input[1]/100.0f;
	Comm_Info.Gimbal.Enemy_Color=(uint8_t)(Comm_Info.Gimbal.Input[2]>>8);
     
}





void CanTX(void )
	{
	
		     CAN2_200_Info.TX[0]=(uint8_t)(Shoot_Info.Output[S1]>>8);
             CAN2_200_Info.TX[1]=(uint8_t)(Shoot_Info.Output[S1]);
             CAN2_200_Info.TX[2]=(uint8_t)(Shoot_Info.Output[S2]>>8);
             CAN2_200_Info.TX[3]=(uint8_t)(Shoot_Info.Output[S2]);
             CAN2_200_Info.TX[4]=(uint8_t)(Shoot_Info.Output[S3]>>8);
             CAN2_200_Info.TX[5]=(uint8_t)(Shoot_Info.Output[S3]);
             USER_CAN_TxMessage(CAN2,0X200,CAN2_200_Info.TX,8);	              
			
			 CAN2_01_Info.TX[0]=(uint8_t)(Gimbal_Info.Pitch_TX[0]);
			 CAN2_01_Info.TX[1]=(uint8_t)(Gimbal_Info.Pitch_TX[1]);
			 CAN2_01_Info.TX[2]=(uint8_t)(Gimbal_Info.Pitch_TX[2]);
			 CAN2_01_Info.TX[3]=(uint8_t)(Gimbal_Info.Pitch_TX[3]);
			 CAN2_01_Info.TX[4]=(uint8_t)(Gimbal_Info.Pitch_TX[4]);
			 CAN2_01_Info.TX[5]=(uint8_t)(Gimbal_Info.Pitch_TX[5]);
			 CAN2_01_Info.TX[6]=(uint8_t)(Gimbal_Info.Pitch_TX[6]);
			 CAN2_01_Info.TX[7]=(uint8_t)(Gimbal_Info.Pitch_TX[7]);

             USER_CAN_TxMessage(CAN2,0x01,CAN2_01_Info.TX,8);
			
		
		
		     CAN1_1ff_Info.TX[0]=(uint8_t)(Gimbal_Info.Yaw_Output[0]>>8);
		     CAN1_1ff_Info.TX[1]=(uint8_t)(Gimbal_Info.Yaw_Output[0]);
			 
		     CAN1_1ff_Info.TX[2]=(uint8_t)(Gimbal_Info.Yaw_Output[2]>>8);
		     CAN1_1ff_Info.TX[3]=(uint8_t)(Gimbal_Info.Yaw_Output[2]);
		
		  	 CAN1_1ff_Info.TX[6]=(uint8_t)(Shoot_Info.Output[Toggle]>>8);
		   	 CAN1_1ff_Info.TX[7]=(uint8_t)(Shoot_Info.Output[Toggle]);
 
		     USER_CAN_TxMessage(CAN1,0x1ff,CAN1_1ff_Info.TX,8);
			
			
		     CAN1_110_Info.TX[0]=(uint8_t)(Comm_Info.Chassis.Output[0]>>8);
			 CAN1_110_Info.TX[1]=(uint8_t)(Comm_Info.Chassis.Output[0]);
			 CAN1_110_Info.TX[2]=(uint8_t)(Comm_Info.Chassis.Output[1]>>8);
		     CAN1_110_Info.TX[3]=(uint8_t)(Comm_Info.Chassis.Output[1]);
			 CAN1_110_Info.TX[4]=(uint8_t)(Comm_Info.Chassis.Output[2]>>8);
		     CAN1_110_Info.TX[5]=(uint8_t)(Comm_Info.Chassis.Output[2]);
			 CAN1_110_Info.TX[6]=(uint8_t)(Comm_Info.Chassis.Output[3]>>8);
		     CAN1_110_Info.TX[7]=(uint8_t)(Comm_Info.Chassis.Output[3]);
			 
			 USER_CAN_TxMessage(CAN1,0x110,CAN1_110_Info.TX,8);
			 
	}










	void Serial(void)
{
		TickType_t systick = 0;


		systick = osKernelSysTick();
//		serial_test++;
//  myprintf(Shoot_Info.Speed,-SHOOT_Motor[S1].Data.velocity,SHOOT_Motor[S2].Data.velocity,-SHOOT_Motor[S3].Data.velocity);
	
//	 myprintf((int16_t)Vision_Info.target_Yaw*100.f,(int16_t)INS_Info.yaw_tolangle*100.f,Vision_Info.IF_Fire_Accept,0);
	 myprintf( Vision_Info.IF_Fire_Accept,Vision_Info.IF_Fire_Accept,Vision_Info.IF_Fire_Accept,Vision_Info.IF_Fire_Accept);



}



