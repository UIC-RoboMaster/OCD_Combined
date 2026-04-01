/**
  ******************************************************************************
  * @file           : CAN_Task.c
  * @brief          : CAN task
  * @author         : GrassFam Wang
  * @date           : 2025/1/22
  * @version        : v1.1
  ******************************************************************************
  * @attention      : None
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "cmsis_os.h"
#include "CAN_Task.h"
#include "Control_Task.h"
#include "INS_Task.h"
#include "Motor.h"
#include "bsp_can.h"
#include "CRC.h"
#include "bsp_uart.h"
#include "Remote_Control.h"
#include "Control_Task.h"

uint8_t cantx_data_advace[8];
uint8_t cantx_data_course[8];
uint8_t cantx_data_Supercap[8];
uint8_t *robot_pos_x;
uint8_t *robot_pos_y;
uint8_t *hero_x;
uint8_t *hero_y;
uint8_t *standard_3_x;
uint8_t *standard_3_y;
uint8_t *initial_speed;
uint16_t Hp_test;
extern UART_HandleTypeDef huart1; 
void Referee_System_Sentry();
Sentry_Tx_Referee_t Sentry_Tx_Referee;
sentry_status_t sentry_status; 

/* USER CODE BEGIN Header_CAN_Task */
/**
* @brief Function implementing the StartCANTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_CAN_Task */

 void CAN_Task(void const * argument)
{
	Sentry_Tx_Referee.header.SOF=0xA5;
  Sentry_Tx_Referee.header.length=10;
  Sentry_Tx_Referee.data.data_cmd_id=0x0120;	
	Sentry_Tx_Referee.data.receiver_id=0x8080;
	Sentry_Tx_Referee.cmd_id=0x0301;
	Sentry_Tx_Referee.data.sender_id=107;	//blue/////red 7
	Sentry_Tx_Referee.data.sentry_cmd=1;
	
 uint8_t CAN_FD_Tx_Buffer[64] = { 0 };
  TickType_t CAN_Task_SysTick = 0;
	for(;;)
  {
  CAN_Task_SysTick = osKernelSysTick();		
		FDCAN1_TxFrame.Header.Identifier=0x200;
	  cantx_data_advace[0]=(uint8_t)(Chassis_Info.Output.Chassis_Velocity[0]>>8);
		cantx_data_advace[1]=(uint8_t)(Chassis_Info.Output.Chassis_Velocity[0]);
		cantx_data_advace[2]=(uint8_t)(Chassis_Info.Output.Chassis_Velocity[1]>>8);
		cantx_data_advace[3]=(uint8_t)(Chassis_Info.Output.Chassis_Velocity[1]);
		cantx_data_advace[4]=(uint8_t)(Chassis_Info.Output.Chassis_Velocity[2]>>8);
		cantx_data_advace[5]=(uint8_t)(Chassis_Info.Output.Chassis_Velocity[2]);
		cantx_data_advace[6]=(uint8_t)(Chassis_Info.Output.Chassis_Velocity[3]>>8);
		cantx_data_advace[7]=(uint8_t)(Chassis_Info.Output.Chassis_Velocity[3]);
	USER_CAN_TxMessage(&FDCAN1_TxFrame,Motor_Advance,cantx_data_advace); 
	 	
	FDCAN2_TxFrame.Header.Identifier=0x200;
		cantx_data_course[0]=(uint8_t)(Chassis_Info.Output.Chassis_Angel[0]>>8);
		cantx_data_course[1]=(uint8_t)(Chassis_Info.Output.Chassis_Angel[0]);
	 	cantx_data_course[2]=(uint8_t)(Chassis_Info.Output.Chassis_Angel[1]>>8);
		cantx_data_course[3]=(uint8_t)(Chassis_Info.Output.Chassis_Angel[1]);
		cantx_data_course[4]=(uint8_t)(Chassis_Info.Output.Chassis_Angel[2]>>8);
		cantx_data_course[5]=(uint8_t)(Chassis_Info.Output.Chassis_Angel[2]);
		cantx_data_course[6]=(uint8_t)(Chassis_Info.Output.Chassis_Angel[3]>>8);
		cantx_data_course[7]=(uint8_t)(Chassis_Info.Output.Chassis_Angel[3]);
    USER_CAN_TxMessage(&FDCAN2_TxFrame,Motor_Course,cantx_data_course); 
	
	 FDCAN1_TxFrame.Header.Identifier=0x1FE;
	 YAW_Motor.CANFrame.TxStdId=0x1fe;
	 FDCAN1_TxFrame.Data[0] = (uint8_t)(Control_Info.Yaw_Output>>8);	
	 FDCAN1_TxFrame.Data[1] = (uint8_t)(Control_Info.Yaw_Output);	
 USER_CAN_TxMessage(&FDCAN1_TxFrame,&YAW_Motor, FDCAN1_TxFrame.Data); 


	 FDCAN2_TxFrame.Header.Identifier=0x1FF;
	 Shoot_Motor.CANFrame.TxStdId=0x1ff;
	 FDCAN2_TxFrame.Data[2] = (uint8_t)(Control_Info.Shoot_Output>>8);	  
	 FDCAN2_TxFrame.Data[3] = (uint8_t)(Control_Info.Shoot_Output);	
	 USER_CAN_TxMessage(&FDCAN2_TxFrame,&Shoot_Motor,FDCAN2_TxFrame.Data); 
	 
	 
	FDCAN2_TxFrame.Header.Identifier=0x210;
	 cantx_data_Supercap[0] = (uint8_t)(Referee_System_Info.robot_status.chassis_power_limit>>8);	
	 cantx_data_Supercap[1] = (uint8_t)(Referee_System_Info.robot_status.chassis_power_limit);	
	 cantx_data_Supercap[2] = (uint8_t)(Referee_System_Info.power_heat_data.buffer_energy);		
	 cantx_data_Supercap[4] =  Chassis_Info.Supercap.Mode;
	USER_CAN_TxMessage(&FDCAN1_TxFrame,&Super_Cap,cantx_data_Supercap);  
	 
	
	 
	 
//	 //裁判系统———决策
//	robot_pos_x=(uint8_t*)&Referee_System_Info.robot_pos.x;
//	robot_pos_y=(uint8_t*)&Referee_System_Info.robot_pos.y;
	initial_speed =(uint8_t*)&Referee_System_Info.shoot_data.initial_speed;

//	hero_x=(uint8_t*)&Referee_System_Info.ground_robot_position.hero_x;
//	hero_y=(uint8_t*)&Referee_System_Info.ground_robot_position.hero_y;

//	standard_3_x=(uint8_t*)&Referee_System_Info.ground_robot_position.standard_3_x;
//	standard_3_y=(uint8_t*)&Referee_System_Info.ground_robot_position.standard_3_y;
//	
//	

		FDCAN3_TxFrame.Header.Identifier=0X400;
//	CAN_FD_Tx_Buffer[1]=(uint8_t)(Referee_System_Info.game_status.stage_remain_time>>8); //游戏剩余时间
//	CAN_FD_Tx_Buffer[2]=(Referee_System_Info.game_status.stage_remain_time);

  //	事件状态
	CAN_FD_Tx_Buffer[0]=((Referee_System_Info.rfid_status.rfid_status>>19)&0x01);   //补给区状态
	CAN_FD_Tx_Buffer[1]=((Referee_System_Info.rfid_status.rfid_status>>23)&0x01);  // 中央得分点状态
  //中心增益点的占领状态，0 为未被占领，1 为被己方占领，2 为被对方占领，3 为被双方占领
 CAN_FD_Tx_Buffer[2]=((Referee_System_Info.event_data.event_data>>23)&0x03); 
// CAN_FD_Tx_Buffer[3] =0;
 if (Referee_System_Info.robot_status.robot_id==107){
	 if((Referee_System_Info.game_robot_HP.red_1_robot_HP <30.0f)&&(Referee_System_Info.game_robot_HP.red_1_robot_HP < 30.0f))
		CAN_FD_Tx_Buffer[3] = 1;		
	else 	CAN_FD_Tx_Buffer[3] = 0;
  CAN_FD_Tx_Buffer[6]=(Referee_System_Info.game_robot_HP.blue_1_robot_HP>>8);  //对面剩余血量
	CAN_FD_Tx_Buffer[7]=(Referee_System_Info.game_robot_HP.blue_1_robot_HP);
	CAN_FD_Tx_Buffer[8]=(Referee_System_Info.game_robot_HP.blue_3_robot_HP>>8);  //对面剩余血量
	CAN_FD_Tx_Buffer[9]=(Referee_System_Info.game_robot_HP.blue_3_robot_HP);
	CAN_FD_Tx_Buffer[10]=(Referee_System_Info.game_robot_HP.blue_7_robot_HP>>8);  //对面剩余血量
	CAN_FD_Tx_Buffer[11]=(Referee_System_Info.game_robot_HP.blue_7_robot_HP);
 }
 else if(Referee_System_Info.robot_status.robot_id==7){
	 if((Referee_System_Info.game_robot_HP.red_1_robot_HP <30.0f)&&(Referee_System_Info.game_robot_HP.red_1_robot_HP < 30.0f))
		CAN_FD_Tx_Buffer[3] = 1;		
	else 	CAN_FD_Tx_Buffer[3] = 0;
  CAN_FD_Tx_Buffer[6]=(Referee_System_Info.game_robot_HP.red_1_robot_HP>>8);  //对面剩余血量
	CAN_FD_Tx_Buffer[7]=(Referee_System_Info.game_robot_HP.red_1_robot_HP);
	CAN_FD_Tx_Buffer[8]=(Referee_System_Info.game_robot_HP.red_3_robot_HP>>8);  //对面剩余血量
	CAN_FD_Tx_Buffer[9]=(Referee_System_Info.game_robot_HP.red_3_robot_HP);
	CAN_FD_Tx_Buffer[10]=(Referee_System_Info.game_robot_HP.red_7_robot_HP>>8);  //对面剩余血量
	CAN_FD_Tx_Buffer[11]=(Referee_System_Info.game_robot_HP.red_7_robot_HP);
 }
  CAN_FD_Tx_Buffer[4]=(Referee_System_Info.robot_status.current_HP>>8);  //剩余血量
	CAN_FD_Tx_Buffer[5]=(Referee_System_Info.robot_status.current_HP);
	
	CAN_FD_Tx_Buffer[12] =   *initial_speed;
	CAN_FD_Tx_Buffer[13] =  *(initial_speed + 1);
	CAN_FD_Tx_Buffer[14] =  *(initial_speed + 2);
	CAN_FD_Tx_Buffer[15] =   *(initial_speed + 3);



	  
//	CAN_FD_Tx_Buffer[12] = Referee_System_Info.referee_warning.level;
//	CAN_FD_Tx_Buffer[13] = Referee_System_Info.referee_warning.offending_robot_id;
//	CAN_FD_Tx_Buffer[14] = Referee_System_Info.referee_warning.count;
 
CAN_FD_Tx_Buffer[6] = Referee_System_Info.hurt_data.armor_id;//装甲ID
CAN_FD_Tx_Buffer[7] = Referee_System_Info.hurt_data.HP_deduction_reason;  //血量扣除原因
 
	
	HAL_FDCAN_AddMessageToTxFifoQ(FDCAN3_TxFrame.hcan,&FDCAN3_TxFrame.Header,CAN_FD_Tx_Buffer); 

Referee_System_Sentry();

		osDelay(1);
  }
 
}

 //复活
void Referee_System_Sentry(){                                                                                                                                               
static uint8_t seq;		
Sentry_Tx_Referee.header.seq=seq++;

append_CRC8_check_sum((uint8_t *)&Sentry_Tx_Referee.header,5);	
	
append_CRC16_check_sum((uint8_t *)&Sentry_Tx_Referee,19);

HAL_UART_Transmit(&huart1, (uint8_t *)&Sentry_Tx_Referee, 19, 20);

sentry_status.out_fight=(Referee_System_Info.sentry_info.sentry_info_2&1);
}
