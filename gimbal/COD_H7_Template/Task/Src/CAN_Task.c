#include "CAN_Task.h"
#include "bsp_can.h"
#include "cmsis_os.h"
#include "Motor.h"
#include "pid.h"
#include "usart.h"
#include "remote_control.h"
#include "math.h"
#include "arm_math.h"
#include "Control_Task.h"
#include "INS_Task.h"
#include "bsp_uart.h"
#include "minipc.h"
#include "usbd_cdc_if.h"
#define MINIPC_SENDLENGTH 24U
#define MINIPC_REFEREE_SYSTEM_SENDLENGTH 31U
#define rad_angle 57.295779513f
__attribute__((section (".RAM_D1")))  uint8_t Buffer[40];
uint8_t *minipc_yaw;
uint8_t *minipc_roll;
uint8_t *minipc_pitch;
uint8_t *navagation_x;
uint8_t *navagation_y;
uint8_t *navagation_z;

uint8_t MiniPC_SendBuf[MINIPC_SENDLENGTH];
uint8_t MiniPC_Referee_System_SendBuf[MINIPC_REFEREE_SYSTEM_SENDLENGTH];
uint8_t can_tx[8];
uint8_t can_tx_pitch[8];
uint8_t *Yaw_Ange;
uint8_t *Yaw_Gyro;
uint8_t *target_yaw;
uint8_t *distance_target;

uint8_t* vision_test_robot_x;
uint8_t* vision_test_robot_y;
uint8_t* vision_test_robot_angle;
uint16_t test_dma;

uint8_t home=2;
TickType_t CAN_Task_Systick;
uint8_t CAN_FD_Tx_Buffer[64] = { 0 };

 void CAN_Task(void const * argument)
{
   //TickType_t systick = 0;

	for(;;)
  {
    CAN_Task_Systick = osKernelSysTick();
	
		Yaw_Ange = (uint8_t *)&INS_Info.Yaw_Angle;
		Yaw_Gyro =  (uint8_t *)&INS_Info.Yaw_Gyro;
		target_yaw = (uint8_t *)&Auto_aim.Yaw;
		navagation_x=(uint8_t *)&Navagation.vx;
		navagation_y=(uint8_t *)&Navagation.vy;
		navagation_z=(uint8_t *)&Navagation.vz;
		distance_target=(uint8_t *)&Auto_aim.distance;
		
		FDCAN3_TxFrame.Header.Identifier=0X400;
		CAN_FD_Tx_Buffer[0] = *Yaw_Ange;
	  CAN_FD_Tx_Buffer[1] = *(Yaw_Ange + 1);
		CAN_FD_Tx_Buffer[2] = *(Yaw_Ange + 2);
		CAN_FD_Tx_Buffer[3] = *(Yaw_Ange + 3);
		
    CAN_FD_Tx_Buffer[4] =  (remote_ctrl.rc.s[1] << 3 | remote_ctrl.rc.s[0]);// s1 + s0
		
		CAN_FD_Tx_Buffer[5] =  (uint8_t)(remote_ctrl.rc.ch[0]);
		CAN_FD_Tx_Buffer[6] =  (uint8_t)(remote_ctrl.rc.ch[0] >> 8);//ch1
		CAN_FD_Tx_Buffer[7] =  (uint8_t)(remote_ctrl.rc.ch[1]);
		CAN_FD_Tx_Buffer[8] =  (uint8_t)(remote_ctrl.rc.ch[1] >> 8);//ch2
		CAN_FD_Tx_Buffer[9] =  (uint8_t)(remote_ctrl.rc.ch[2]);
		CAN_FD_Tx_Buffer[10] =  (uint8_t)(remote_ctrl.rc.ch[2]>>8);
		CAN_FD_Tx_Buffer[11] =  (uint8_t)(remote_ctrl.rc.ch[3]);
		CAN_FD_Tx_Buffer[12] =  (uint8_t)(remote_ctrl.rc.ch[3]>>8);
		CAN_FD_Tx_Buffer[13] =  (uint8_t)(remote_ctrl.rc.ch[4]);
		CAN_FD_Tx_Buffer[14] =  (uint8_t)(remote_ctrl.rc.ch[4]>>8);
		
		CAN_FD_Tx_Buffer[15] = *Yaw_Gyro;
	  CAN_FD_Tx_Buffer[16] = *(Yaw_Gyro + 1);
		CAN_FD_Tx_Buffer[17] = *(Yaw_Gyro + 2);
		CAN_FD_Tx_Buffer[18] = *(Yaw_Gyro + 3);
		
		CAN_FD_Tx_Buffer[19]=*target_yaw;
		CAN_FD_Tx_Buffer[20]=*(target_yaw+1);
		CAN_FD_Tx_Buffer[21]=*(target_yaw+2);
		CAN_FD_Tx_Buffer[22]=*(target_yaw+3);
		
		CAN_FD_Tx_Buffer[23]=*navagation_x;
		CAN_FD_Tx_Buffer[24]=*(navagation_x+1);
		CAN_FD_Tx_Buffer[25]=*(navagation_x+2);
		CAN_FD_Tx_Buffer[26]=*(navagation_x+3);
		
		CAN_FD_Tx_Buffer[27]=*navagation_y;
		CAN_FD_Tx_Buffer[28]=*(navagation_y+1);
		CAN_FD_Tx_Buffer[29]=*(navagation_y+2);
		CAN_FD_Tx_Buffer[30]=*(navagation_y+3);
		
		CAN_FD_Tx_Buffer[31]=*navagation_z;
		CAN_FD_Tx_Buffer[32]=*(navagation_z+1);
		CAN_FD_Tx_Buffer[33]=*(navagation_z+2);
		CAN_FD_Tx_Buffer[34]=*(navagation_z+3);
		CAN_FD_Tx_Buffer[35]=Auto_aim.fire;
		
		CAN_FD_Tx_Buffer[36] = *distance_target;
	  CAN_FD_Tx_Buffer[37] = *(distance_target + 1);
		CAN_FD_Tx_Buffer[38] = *(distance_target + 2);
		CAN_FD_Tx_Buffer[39] = *(distance_target + 3);
		CAN_FD_Tx_Buffer[40]=remote_ctrl.rc_lost;
		CAN_FD_Tx_Buffer[41]=Navagation.spin_t;
		
	HAL_FDCAN_AddMessageToTxFifoQ(FDCAN3_TxFrame.hcan,&FDCAN3_TxFrame.Header,CAN_FD_Tx_Buffer);
	 
	
	  can_tx[0]=(uint8_t)( gimbal.shoot.output[0]>>8);
		can_tx[1]=(uint8_t) gimbal.shoot.output[0];
		can_tx[2]=(uint8_t)(gimbal.shoot.output[1]>>8);
		can_tx[3]=(uint8_t)gimbal.shoot.output[1];

			USER_CAN_TxMessage(&FDCAN1_TxFrame,Gimbal_MOTOR,can_tx);
	
		can_tx_pitch[0]=(uint8_t)(gimbal.pitch.output>>8);
		can_tx_pitch[1]=(uint8_t)(gimbal.pitch.output);
	 USER_CAN_TxMessage(&FDCAN1_TxFrame,&Gimbal_MOTOR[2],can_tx_pitch);
    		
				
				
				

				Auto_aim_Send.pitch=INS_Info.Pitch_Angle;
				Auto_aim_Send.roll=INS_Info.Roll_Angle;
				minipc_yaw=(uint8_t*)&INS_Info.Yaw_Angle;
				minipc_roll= (uint8_t*)&INS_Info.Roll_Angle;
				minipc_pitch= (uint8_t*)&INS_Info.Pitch_Angle;
				     
				if(((Referee_System_vision.remaining_power >> 1) & 1)==1)
				Referee_System_vision.Low = 15;
				 MiniPC_SendBuf[0]=Auto_aim_Send.header;
				 MiniPC_SendBuf[1]=Auto_aim_Send.mode;
				 MiniPC_SendBuf[2]=*minipc_pitch;
				 MiniPC_SendBuf[3]=*(minipc_pitch + 1);
				 MiniPC_SendBuf[4]=*(minipc_pitch + 2);
				 MiniPC_SendBuf[5]=*(minipc_pitch + 3);
				 MiniPC_SendBuf[6]=*minipc_roll;
				 MiniPC_SendBuf[7]=*(minipc_roll + 1);
				 MiniPC_SendBuf[8]=*(minipc_roll + 2);
				 MiniPC_SendBuf[9]=*(minipc_roll + 3);				 
				 MiniPC_SendBuf[10]=*minipc_yaw;
				 MiniPC_SendBuf[11]=*(minipc_yaw + 1);
				 MiniPC_SendBuf[12]=*(minipc_yaw + 2);
				 MiniPC_SendBuf[13]=*(minipc_yaw + 3);
        //Referee_System_vision.outpost_HP=1000;
				MiniPC_SendBuf[14]=(uint8_t)(Referee_System_vision.current_hp);
				MiniPC_SendBuf[15]=(uint8_t)(Referee_System_vision.current_hp>>8);
				MiniPC_SendBuf[16]=home;
				MiniPC_SendBuf[17]=(uint8_t)(Referee_System_vision.outpost_HP);
				MiniPC_SendBuf[18]=(uint8_t)(Referee_System_vision.outpost_HP>>8);
				//Referee_System_vision.Low=15;
         MiniPC_SendBuf[19]=Referee_System_vision.Low;
				 MiniPC_SendBuf[20]=(uint8_t)(Referee_System_vision.projectile_allowance_17mm);
				 MiniPC_SendBuf[21]=(uint8_t)(Referee_System_vision.projectile_allowance_17mm>>8);
				 MiniPC_SendBuf[22]=0;
				 MiniPC_SendBuf[23]= 0x0d;
				 
				 
				 
				 
				 
				 
	     CDC_Transmit_HS(MiniPC_SendBuf,MINIPC_SENDLENGTH);
			
			
			

			
			
			
			
		osDelay(1);
  }
 
}




