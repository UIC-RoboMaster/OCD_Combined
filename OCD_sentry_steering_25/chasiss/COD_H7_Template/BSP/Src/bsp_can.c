#include "fdcan.h"
#include "bsp_can.h"
#include "Motor.h"
#include "Control_Task.h"
#include "bsp_uart.h"
#include "remote_control.h"
static float bit8TOfloat32_commit(uint8_t change_info[4]);
uint32_t sysclock_can;
UART_485_Info_Typedef UART_485_COMMUNICATE;
FDCAN_RxFrame_TypeDef FDCAN_RxFIFO0Frame;
FDCAN_RxFrame_TypeDef FDCAN_RxFIFO1Frame;
uint8_t CAN_RX_Buffer[64];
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

//  HAL_FDCAN_EnableTxDelayCompensation(&hfdcan2);
// 
//  HAL_FDCAN_ConfigTxDelayCompensation(&hfdcan2,14,14);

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
  
  DJI_Motor_Info_Update(StdId,Data,&Motor_advance[0]);
	DJI_Motor_Info_Update(StdId,Data,&Motor_advance[1]);
	DJI_Motor_Info_Update(StdId,Data,&Motor_advance[2]);
	DJI_Motor_Info_Update(StdId,Data,&Motor_advance[3]);
	DJI_Motor_Info_Update(StdId,Data,&Shoot_MOTOR[0]);
	sysclock_can = HAL_GetTick();


}

static void FDCAN3_RxFifo1RxHandler(uint32_t *StdId,uint8_t Data[8])
{
	
	        if(*StdId==0X400)
					{
						UART_485_COMMUNICATE.Yaw_int[0] = CAN_RX_Buffer[0];
						UART_485_COMMUNICATE.Yaw_int[1] = CAN_RX_Buffer[1];
						UART_485_COMMUNICATE.Yaw_int[2] = CAN_RX_Buffer[2];
						UART_485_COMMUNICATE.Yaw_int[3] = CAN_RX_Buffer[3];
            remote_ctrl.rc.s[0]=(CAN_RX_Buffer[4] &0x07);
						remote_ctrl.rc.s[1]=((CAN_RX_Buffer[4] &0x38) >> 3);
						remote_ctrl.rc.ch[0]=(CAN_RX_Buffer[6]<<8) | CAN_RX_Buffer[5];
						remote_ctrl.rc.ch[1]=(CAN_RX_Buffer[8]<<8) | CAN_RX_Buffer[7];
						remote_ctrl.rc.ch[2]=(CAN_RX_Buffer[10]<<8) | CAN_RX_Buffer[9];
						remote_ctrl.rc.ch[3]=(CAN_RX_Buffer[12]<<8) | CAN_RX_Buffer[11];
						remote_ctrl.rc.ch[4]=(CAN_RX_Buffer[14]<<8) | CAN_RX_Buffer[13];
                  
						UART_485_COMMUNICATE.Yaw_int_gyro[0] = CAN_RX_Buffer[15];
						UART_485_COMMUNICATE.Yaw_int_gyro[1] = CAN_RX_Buffer[16];
						UART_485_COMMUNICATE.Yaw_int_gyro[2] = CAN_RX_Buffer[17];
						UART_485_COMMUNICATE.Yaw_int_gyro[3] = CAN_RX_Buffer[18];
						
						UART_485_COMMUNICATE.Minipc_int[0]=CAN_RX_Buffer[19];
						UART_485_COMMUNICATE.Minipc_int[1]=CAN_RX_Buffer[20];
						UART_485_COMMUNICATE.Minipc_int[2]=CAN_RX_Buffer[21];
						UART_485_COMMUNICATE.Minipc_int[3]=CAN_RX_Buffer[22];
						UART_485_COMMUNICATE.navagation_x_init[0]=CAN_RX_Buffer[23];
						UART_485_COMMUNICATE.navagation_x_init[1]=CAN_RX_Buffer[24];
						UART_485_COMMUNICATE.navagation_x_init[2]=CAN_RX_Buffer[25];
						UART_485_COMMUNICATE.navagation_x_init[3]=CAN_RX_Buffer[26];
						
						UART_485_COMMUNICATE.navagation_y_init[0]=CAN_RX_Buffer[27];
						UART_485_COMMUNICATE.navagation_y_init[1]=CAN_RX_Buffer[28];
						UART_485_COMMUNICATE.navagation_y_init[2]=CAN_RX_Buffer[29];
						UART_485_COMMUNICATE.navagation_y_init[3]=CAN_RX_Buffer[30];
						
						UART_485_COMMUNICATE.navagation_z_init[0]=CAN_RX_Buffer[31];
						UART_485_COMMUNICATE.navagation_z_init[1]=CAN_RX_Buffer[32];
						UART_485_COMMUNICATE.navagation_z_init[2]=CAN_RX_Buffer[33];
						UART_485_COMMUNICATE.navagation_z_init[3]=CAN_RX_Buffer[34];
						UART_485_COMMUNICATE.fire=CAN_RX_Buffer[35];
						UART_485_COMMUNICATE.distance_int[0]=CAN_RX_Buffer[36];
						UART_485_COMMUNICATE.distance_int[1]=CAN_RX_Buffer[37];
						UART_485_COMMUNICATE.distance_int[2]=CAN_RX_Buffer[38];
						UART_485_COMMUNICATE.distance_int[3]=CAN_RX_Buffer[39];
						remote_ctrl.rc_lost=CAN_RX_Buffer[40];
						Navagation.spin=CAN_RX_Buffer[41];
						
						UART_485_COMMUNICATE.Minipc_yaw=bit8TOfloat32_commit(UART_485_COMMUNICATE.Minipc_int); 
						UART_485_COMMUNICATE.yaw_angle = bit8TOfloat32_commit(UART_485_COMMUNICATE.Yaw_int); 
						UART_485_COMMUNICATE.Yaw_Gyro  = bit8TOfloat32_commit(UART_485_COMMUNICATE.Yaw_int_gyro); 
						Navagation.Vx=bit8TOfloat32_commit(UART_485_COMMUNICATE.navagation_x_init);
						Navagation.Vy=bit8TOfloat32_commit(UART_485_COMMUNICATE.navagation_y_init);
						Navagation.Vz=bit8TOfloat32_commit(UART_485_COMMUNICATE.navagation_z_init);
						UART_485_COMMUNICATE.distance=bit8TOfloat32_commit(UART_485_COMMUNICATE.distance_int);
	
           }
	
	
}
static void FDCAN2_RxFifo0RxHandler(uint32_t *StdId,uint8_t Data[8])
{
 DJI_Motor_Info_Update(StdId,Data,&YAW_MOTOR[0]);
	
	
  DJI_Motor_Info_Update(StdId,Data,&Motor_Course[0]);
	DJI_Motor_Info_Update(StdId,Data,&Motor_Course[1]);
	DJI_Motor_Info_Update(StdId,Data,&Motor_Course[2]);
  DJI_Motor_Info_Update(StdId,Data,&Motor_Course[3]);
	  if (*StdId == 0x220)
  {
Chassis_Info.Supercapacitor.Chassis_Power = ((int16_t)Data[0] << 8 | (int16_t)Data[1]) / 100.f;
Chassis_Info.Supercapacitor.Power_energy_int[0]=Data[4];
Chassis_Info.Supercapacitor.Power_energy_int[1]=Data[5];	
Chassis_Info.Supercapacitor.Power_energy_int[2]=Data[6];	
Chassis_Info.Supercapacitor.Power_energy_int[3]=Data[7];	
Chassis_Info.Supercapacitor.Power_energy=bit8TOfloat32_commit(Chassis_Info.Supercapacitor.Power_energy_int);


		
Chassis_Info.Supercapacitor.flag=true;
  }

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
  
	HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO1, &FDCAN_RxFIFO1Frame.Header, CAN_RX_Buffer);
	FDCAN3_RxFifo1RxHandler(&FDCAN_RxFIFO1Frame.Header.Identifier,CAN_RX_Buffer);
	
}
	

void USER_CAN_TxMessage(FDCAN_TxFrame_TypeDef *TxFrame,DJI_Motor_Info_Typedef*DJI_MOTOR,uint8_t data[8])
{

 TxFrame->Header.Identifier = DJI_MOTOR->CANFrame.TxStdId;
	
	HAL_FDCAN_AddMessageToTxFifoQ(TxFrame->hcan,&TxFrame->Header,data);
}	



static float bit8TOfloat32_commit(uint8_t change_info[4])
{
	union
	{
    float float32;
		uint8_t  byte[4];
	}u32val;

  u32val.byte[0] = change_info[0];
  u32val.byte[1] = change_info[1];
  u32val.byte[2] = change_info[2];
  u32val.byte[3] = change_info[3];

	return u32val.float32;
}
