#include "fdcan.h"
#include "bsp_can.h"
#include "Motor.h"
#include "Control_Task.h"
#include "Referee_System.h"
#include "CAN_Task.h"
#include "minipc.h"
uint8_t CAN_Rx_Buffer[64];
FDCAN_RxFrame_TypeDef FDCAN_RxFIFO0Frame;
FDCAN_RxFrame_TypeDef FDCAN_RxFIFO1Frame;

FDCAN_TxFrame_TypeDef FDCAN1_TxFrame = {
	.hcan = &hfdcan1,
  .Header.IdType = FDCAN_STANDARD_ID, 
  .Header.TxFrameType = FDCAN_DATA_FRAME,
  .Header.DataLength = 8,
	.Header.ErrorStateIndicator =  FDCAN_ESI_ACTIVE,
  .Header.BitRateSwitch = FDCAN_BRS_OFF,
  .Header.FDFormat =  FDCAN_CLASSIC_CAN,           
  .Header.TxEventFifoControl =  FDCAN_NO_TX_EVENTS,  
  .Header.MessageMarker = 0,
};

FDCAN_TxFrame_TypeDef FDCAN2_TxFrame = {
   .hcan = &hfdcan2,
  .Header.IdType = FDCAN_STANDARD_ID, 
  .Header.TxFrameType = FDCAN_DATA_FRAME,
  .Header.DataLength = 8,
	.Header.ErrorStateIndicator =  FDCAN_ESI_ACTIVE,
  .Header.BitRateSwitch = FDCAN_BRS_OFF,
  .Header.FDFormat =  FDCAN_CLASSIC_CAN,           
  .Header.TxEventFifoControl =  FDCAN_NO_TX_EVENTS,  
  .Header.MessageMarker = 0,
};

FDCAN_TxFrame_TypeDef FDCAN3_TxFrame = {
  .hcan = &hfdcan3,
  .Header.IdType = FDCAN_STANDARD_ID, 
  .Header.TxFrameType = FDCAN_DATA_FRAME,
  .Header.DataLength = 15,
	.Header.ErrorStateIndicator =  FDCAN_ESI_ACTIVE,
  .Header.BitRateSwitch = FDCAN_BRS_ON,
  .Header.FDFormat =  FDCAN_FD_CAN,           
  .Header.TxEventFifoControl =  FDCAN_NO_TX_EVENTS,
	.Header.MessageMarker = 0,
};

void BSP_FDCAN_Init(void){

  FDCAN_FilterTypeDef FDCAN1_FilterConfig;
	
	FDCAN1_FilterConfig.IdType = FDCAN_STANDARD_ID; // 过滤标准ID，经典CAN只有标准ID
  FDCAN1_FilterConfig.FilterIndex = 0;           //过滤器编号，用几路CAN就依次类推0、1、2....
  FDCAN1_FilterConfig.FilterType = FDCAN_FILTER_MASK; //过滤器Mask模式 关乎到下面ID1、ID2的配置
  FDCAN1_FilterConfig.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;//选择哪个FIFO区接收，根据你CubeMX的配置来，FIFO1就改成FDCAN_FILTER_TO_RXFIFO1
  FDCAN1_FilterConfig.FilterID1 = 0x00000000; // 这个都行，只要ID2配置0x00000000就不会过滤调任何ID
  FDCAN1_FilterConfig.FilterID2 = 0x00000000; //理由如上
  
  HAL_FDCAN_ConfigFilter(&hfdcan1, &FDCAN1_FilterConfig); //将上述配置到CAN1
		
  HAL_FDCAN_ConfigGlobalFilter(&hfdcan1, FDCAN_REJECT, FDCAN_REJECT, FDCAN_FILTER_REMOTE, FDCAN_FILTER_REMOTE); //开启CAN1的全局过滤，就是开启过滤器
 
  HAL_FDCAN_ActivateNotification(&hfdcan1, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0);//打开FIFO0区的新数据接收中断，
  
  HAL_FDCAN_Start(&hfdcan1);//使能CAN1
 	
	
	
	FDCAN_FilterTypeDef FDCAN2_FilterConfig;
	
	FDCAN2_FilterConfig.IdType = FDCAN_STANDARD_ID;
  FDCAN2_FilterConfig.FilterIndex = 0;
  FDCAN2_FilterConfig.FilterType = FDCAN_FILTER_MASK;
  FDCAN2_FilterConfig.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
  FDCAN2_FilterConfig.FilterID1 = 0x00000000; 
  FDCAN2_FilterConfig.FilterID2 = 0x00000000; 
  
	HAL_FDCAN_ConfigFilter(&hfdcan2, &FDCAN2_FilterConfig);

  HAL_FDCAN_ConfigGlobalFilter(&hfdcan2, FDCAN_REJECT, FDCAN_REJECT, FDCAN_FILTER_REMOTE, FDCAN_FILTER_REMOTE);

  HAL_FDCAN_ActivateNotification(&hfdcan2, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0);

  HAL_FDCAN_Start(&hfdcan2);
  
	FDCAN_FilterTypeDef FDCAN3_FilterConfig;
	
	FDCAN3_FilterConfig.IdType = FDCAN_STANDARD_ID;
  FDCAN3_FilterConfig.FilterIndex = 0;
  FDCAN3_FilterConfig.FilterType = FDCAN_FILTER_MASK;
  FDCAN3_FilterConfig.FilterConfig = FDCAN_FILTER_TO_RXFIFO1;
  FDCAN3_FilterConfig.FilterID1 = 0x00000000; 
  FDCAN3_FilterConfig.FilterID2 = 0x00000000; 
  
	HAL_FDCAN_ConfigFilter(&hfdcan3, &FDCAN3_FilterConfig);

  HAL_FDCAN_ConfigGlobalFilter(&hfdcan3, FDCAN_REJECT, FDCAN_REJECT, FDCAN_FILTER_REMOTE, FDCAN_FILTER_REMOTE);

  HAL_FDCAN_ActivateNotification(&hfdcan3, FDCAN_IT_RX_FIFO1_NEW_MESSAGE, 0);
	 
  HAL_FDCAN_EnableTxDelayCompensation(&hfdcan3);
 
  HAL_FDCAN_ConfigTxDelayCompensation(&hfdcan3,14,14);
 
  HAL_FDCAN_Start(&hfdcan3);
	
}

static void FDCAN1_RxFifo0RxHandler(uint32_t *StdId,uint8_t Data[8])
{
   DJI_Motor_Info_Update(StdId,Data,&Gimbal_MOTOR[0]);
	 DJI_Motor_Info_Update(StdId,Data,&Gimbal_MOTOR[1]);
	DJI_Motor_Info_Update(StdId,Data,&Gimbal_MOTOR[2]);
	


}

static void FDCAN3_RxFifo1RxHandler(uint32_t *StdId,uint8_t Data[8])
{
   if(*StdId==0x300)
	 {
	 					gimbal.shoot.speed_int[0]=CAN_Rx_Buffer[0];
						gimbal.shoot.speed_int[1]=CAN_Rx_Buffer[1];
						gimbal.shoot.speed_int[2]=CAN_Rx_Buffer[2];
						gimbal.shoot.speed_int[3]=CAN_Rx_Buffer[3];
						gimbal.shoot.speed=bit8TOfloat32(gimbal.shoot.speed_int);
	          Referee_System_vision.supply_zone=CAN_Rx_Buffer[4];
	          Referee_System_vision.buff_status=CAN_Rx_Buffer[5];
		        Referee_System_vision.blue_7_robot_hp=((int16_t)CAN_Rx_Buffer[6]<<8|(int16_t)CAN_Rx_Buffer[7]);
		        Referee_System_vision.red_7_robot_hp=((int16_t)CAN_Rx_Buffer[8]<<8|(int16_t)CAN_Rx_Buffer[9]);
		        Referee_System_vision.game_type=CAN_Rx_Buffer[10];
		        Referee_System_vision.game_prograss=CAN_Rx_Buffer[11];
		         Referee_System_vision.stage_temain_time=((int16_t)CAN_Rx_Buffer[12]<<8|(int16_t)CAN_Rx_Buffer[13]);
		         Referee_System_vision.current_hp=((int16_t)CAN_Rx_Buffer[14]<<8|(int16_t)CAN_Rx_Buffer[15]);
		        // Referee_System_vision.remaining_power=CAN_Rx_Buffer[16];
		         Referee_System_vision.projectile_allowance_17mm=((int16_t)CAN_Rx_Buffer[18]<<8|(int16_t)CAN_Rx_Buffer[19]);
		         Referee_System_vision.hurt=CAN_Rx_Buffer[20];
		        //  Referee_System_vision.outpost_HP=((int16_t)CAN_Rx_Buffer[32]<<8|(int16_t)CAN_Rx_Buffer[33]);
	 }
	
}
static void FDCAN2_RxFifo0RxHandler(uint32_t *StdId,uint8_t Data[8])
{


	

}
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{ 
  
	HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &FDCAN_RxFIFO0Frame.Header, FDCAN_RxFIFO0Frame.Data);
	
  if(hfdcan == &hfdcan1){	
	
  FDCAN1_RxFifo0RxHandler(&FDCAN_RxFIFO0Frame.Header.Identifier,FDCAN_RxFIFO0Frame.Data);
	 
	}
	
	if(hfdcan == &hfdcan2){
	 
		FDCAN2_RxFifo0RxHandler(&FDCAN_RxFIFO0Frame.Header.Identifier,FDCAN_RxFIFO0Frame.Data);
	
	}

}
	

void HAL_FDCAN_RxFifo1Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{ 
  
	HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO1, &FDCAN_RxFIFO1Frame.Header, CAN_Rx_Buffer);
	
 	FDCAN3_RxFifo1RxHandler(&FDCAN_RxFIFO1Frame.Header.Identifier,CAN_Rx_Buffer);

	
}
	

void USER_CAN_TxMessage(FDCAN_TxFrame_TypeDef *TxFrame,DJI_Motor_Info_Typedef*DJI_MOTOR,uint8_t data[8])
{

 TxFrame->Header.Identifier = DJI_MOTOR->CANFrame.TxStdId;
	
	HAL_FDCAN_AddMessageToTxFifoQ(TxFrame->hcan,&TxFrame->Header,data);
}	




