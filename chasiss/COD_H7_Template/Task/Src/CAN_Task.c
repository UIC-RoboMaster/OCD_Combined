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
#include "bsp_can.h"
#include "Motor.h"
#include "Config.h"
#include "Referee_System.h"
#include "CRC.h"
void Sentry_Status_Update(Sentry_Tx_Referee_t*pack);
void Referee_System_Sentry();
uint8_t cantx_data_advace[8];
uint8_t cantx_data_course[8];
uint8_t cantx_data_yaw[8];
uint8_t cantx_data_super_cap[8];
uint8_t cantx_data_trigger[8];
sentry_cmd_t sentry_cmd;
robot_interaction_data_t robot_interaction_data;
Sentry_Tx_Referee_t Sentry_Tx_Referee;
sentry_status_t sentry_status; 



uint8_t CAN_FD_Tx_Buffer[64] = { 0 };

__attribute__((section (".RAM_D1")))  uint8_t Buffer[4];

uint8_t *shooot_speed;
uint8_t *robot_pos_x;
uint8_t *robot_pos_y;
uint8_t *robot_pos_angle;


 TickType_t systic_can = 0;
 void CAN_Task(void const * argument)
{
Sentry_Tx_Referee.header.SOF=0xA5;
Sentry_Tx_Referee.header.length=10;
Sentry_Tx_Referee.data.data_cmd_id=0x0120;	
	Sentry_Tx_Referee.data.receiver_id=0x8080;
	Sentry_Tx_Referee.cmd_id=0x0301;
	Sentry_Tx_Referee.data.sender_id=107;	//blue/////red 7
	Sentry_Tx_Referee.data.sentry_cmd=1;
	//Sentry_Tx_Referee.data.user_data =((Sentry_Tx_Referee.data.user_data & ~(0x7FF << 2)) | ((100 & 0x7FF) << 2));//((sentry_cmd.sentry_cmd >> 24) & 0xFF); // 
	//Sentry_Tx_Referee.data.user_data |= (1 << 0);
  //Sentry_Tx_Referee.data.user_data |= (1 << 1);	
	//Sentry_Tx_Referee.data.user_data =1;
	for(;;)
  {
	systic_can = osKernelSysTick();	
	  cantx_data_advace[0]=(uint8_t)(Chassis_Info.Wheel.advance[0]>>8);
		cantx_data_advace[1]=(uint8_t)(Chassis_Info.Wheel.advance[0]);
		cantx_data_advace[2]=(uint8_t)(Chassis_Info.Wheel.advance[1]>>8);
		cantx_data_advace[3]=(uint8_t)(Chassis_Info.Wheel.advance[1]);
		cantx_data_advace[4]=(uint8_t)(Chassis_Info.Wheel.advance[2]>>8);
		cantx_data_advace[5]=(uint8_t)(Chassis_Info.Wheel.advance[2]);
		cantx_data_advace[6]=(uint8_t)(Chassis_Info.Wheel.advance[3]>>8);
		cantx_data_advace[7]=(uint8_t)(Chassis_Info.Wheel.advance[3]);
USER_CAN_TxMessage(&FDCAN1_TxFrame,Motor_advance,cantx_data_advace);  		
		cantx_data_course[0]=(uint8_t)(Chassis_Info.Wheel.course[0]>>8);
		cantx_data_course[1]=(uint8_t)(Chassis_Info.Wheel.course[0]);
		cantx_data_course[2]=(uint8_t)(Chassis_Info.Wheel.course[1]>>8);
		cantx_data_course[3]=(uint8_t)(Chassis_Info.Wheel.course[1]);
		cantx_data_course[4]=(uint8_t)(Chassis_Info.Wheel.course[2]>>8);
		cantx_data_course[5]=(uint8_t)(Chassis_Info.Wheel.course[2]);
		cantx_data_course[6]=(uint8_t)(Chassis_Info.Wheel.course[3]>>8);
		cantx_data_course[7]=(uint8_t)(Chassis_Info.Wheel.course[3]);
USER_CAN_TxMessage(&FDCAN2_TxFrame,Motor_Course,cantx_data_course);  
     cantx_data_yaw[0]=(uint8_t)(YAW_Info.output>>8);
     cantx_data_yaw[1]=(uint8_t)(YAW_Info.output);
	USER_CAN_TxMessage(&FDCAN2_TxFrame,YAW_MOTOR,cantx_data_yaw);
	
	
	
	
	cantx_data_super_cap[6]=Referee_System_Info.game_status.game_progress;
	USER_CAN_TxMessage(&FDCAN2_TxFrame,Super_cap,cantx_data_super_cap);
	
	cantx_data_trigger[0]=(uint8_t)(Chassis_Info.shoot.output>>8);
	cantx_data_trigger[1]=(uint8_t)(Chassis_Info.shoot.output);
	USER_CAN_TxMessage(&FDCAN1_TxFrame,Shoot_MOTOR,cantx_data_trigger);
	
	
	
	
	
	
	
	
	
	
	
	
	
	
	
	FDCAN3_TxFrame.Header.Identifier=0x300;
	shooot_speed=(uint8_t *)&Referee_System_Info.shoot_data.initial_speed;
	robot_pos_x=(uint8_t*)&Referee_System_Info.robot_pos.x;
	robot_pos_y=(uint8_t*)&Referee_System_Info.robot_pos.y;
	robot_pos_angle=(uint8_t*)&Referee_System_Info.robot_pos.angle;
	
	
	
	
	CAN_FD_Tx_Buffer[0]=*shooot_speed;
	CAN_FD_Tx_Buffer[1]=*(shooot_speed+1);
	CAN_FD_Tx_Buffer[2]=*(shooot_speed+2);
	CAN_FD_Tx_Buffer[3]=*(shooot_speed+3);
	
	
  CAN_FD_Tx_Buffer[4]=((Referee_System_Info.rfid_status.rfid_status&0x80000)>>19);//supply_zone
	CAN_FD_Tx_Buffer[5]=((Referee_System_Info.rfid_status.rfid_status&0x800000)>>23);//buff_status
	CAN_FD_Tx_Buffer[6]=(uint8_t)(Referee_System_Info.game_robot_HP.blue_7_robot_HP>>8);
	CAN_FD_Tx_Buffer[7]=(Referee_System_Info.game_robot_HP.blue_7_robot_HP);
	
	CAN_FD_Tx_Buffer[8]=(uint8_t)(Referee_System_Info.game_robot_HP.red_7_robot_HP>>8);
	CAN_FD_Tx_Buffer[9]=(Referee_System_Info.game_robot_HP.red_7_robot_HP);
	
	CAN_FD_Tx_Buffer[10]=Referee_System_Info.game_status.game_type;
	CAN_FD_Tx_Buffer[11]=Referee_System_Info.game_status.game_progress;
	CAN_FD_Tx_Buffer[12]=(uint8_t)(Referee_System_Info.game_status.stage_remain_time>>8);
	CAN_FD_Tx_Buffer[13]=(Referee_System_Info.game_status.stage_remain_time);
	
	CAN_FD_Tx_Buffer[14]=(uint8_t)(Referee_System_Info.robot_status.current_HP>>8);
	CAN_FD_Tx_Buffer[15]=(uint8_t)(Referee_System_Info.robot_status.current_HP);
	CAN_FD_Tx_Buffer[16]=(uint8_t)(Referee_System_Info.buff.remaining_energy);
	
	CAN_FD_Tx_Buffer[18]=(uint8_t)(Referee_System_Info.projectile_allowance.projectile_allowance_17mm>>8);
	CAN_FD_Tx_Buffer[19]=(uint8_t)(Referee_System_Info.projectile_allowance.projectile_allowance_17mm);
	CAN_FD_Tx_Buffer[20]=sentry_status.hurt.symbol;
	
//	CAN_FD_Tx_Buffer[20]=*(robot_pos_x+2);
//	CAN_FD_Tx_Buffer[21]=*(robot_pos_x+3);
//	
//	CAN_FD_Tx_Buffer[22]=*(robot_pos_y);
//	CAN_FD_Tx_Buffer[23]=*(robot_pos_y+1);
//	CAN_FD_Tx_Buffer[24]=*(robot_pos_y+2);
//	CAN_FD_Tx_Buffer[25]=*(robot_pos_y+3);
//	
//	CAN_FD_Tx_Buffer[26]=*(robot_pos_angle);
//	CAN_FD_Tx_Buffer[27]=*(robot_pos_angle+1);
//	CAN_FD_Tx_Buffer[28]=*(robot_pos_angle+2);
//	CAN_FD_Tx_Buffer[29]=*(robot_pos_angle+3);
	
	CAN_FD_Tx_Buffer[30]=((Referee_System_Info.event_data.event_data&0x02)>>2);
	CAN_FD_Tx_Buffer[31]=((Referee_System_Info.event_data.event_data&0x600000)>>21);
	
	if(Referee_System_Info.robot_status.robot_id==7){
	CAN_FD_Tx_Buffer[32]=(uint8_t)(Referee_System_Info.game_robot_HP.red_outpost_HP>>8);
	CAN_FD_Tx_Buffer[33]=(uint8_t)(Referee_System_Info.game_robot_HP.red_outpost_HP);
	}
	else
		if(Referee_System_Info.robot_status.robot_id==107){
	CAN_FD_Tx_Buffer[32]=(uint8_t)(Referee_System_Info.game_robot_HP.blue_outpost_HP>>8);
	CAN_FD_Tx_Buffer[33]=(uint8_t)(Referee_System_Info.game_robot_HP.blue_outpost_HP);
		}
	
	HAL_FDCAN_AddMessageToTxFifoQ(FDCAN3_TxFrame.hcan,&FDCAN3_TxFrame.Header,CAN_FD_Tx_Buffer);
		
	
	Referee_System_Sentry();
	
	
		osDelay(1);
		
		
		
		
		
		
		
  }
 
}
 uint8_t tx_buff[19];


void Referee_System_Sentry()
{                                                                                                                                               
static uint8_t seq;		
Sentry_Tx_Referee.header.seq=seq++;
	
append_CRC8_check_sum((uint8_t *)&Sentry_Tx_Referee.header,5);	
	
append_CRC16_check_sum((uint8_t *)&Sentry_Tx_Referee,19);


HAL_UART_Transmit(&huart1,(uint8_t *)&Sentry_Tx_Referee,19,20);


sentry_status.out_fight=(Referee_System_Info.sentry_info.sentry_info_2&1);
}


void Sentry_Status_Update(Sentry_Tx_Referee_t*pack)
{

	



}	


