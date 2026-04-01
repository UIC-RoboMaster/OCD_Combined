#include "bsp_uart.h"
#include "usart.h"
#include "remote_control.h"
#include <stdio.h>
#include <stdarg.h>
#include "motor.h"
#include "Referee_System.h"
#include "Control_Task.h"
#include "CAN_Task.h"
 void usart_printf(const char *fmt,...){
    static va_list ap;
    static uint16_t len;
    va_start(ap, fmt);
	  __attribute__((section (".AXI_SRAM"))) static uint8_t tx_buf[256] = {0};
    len = vsnprintf((char *)tx_buf,sizeof(tx_buf) ,(char*)fmt, ap);
    
    va_end(ap);

    //HAL_UART_Transmit_DMA(&huart7,(uint8_t*)tx_buf, len);
}

__attribute__((section (".RAM_D1"))) uint8_t Rx_Data[2][40] = {0};
static float bit8TOfloat32_commit(uint8_t change_info[4]);

static void DMA_XferCpltCallback( DMA_HandleTypeDef * hdma);

static void DMA_XferHalfCpltCallback( DMA_HandleTypeDef * hdma);

static void USER_USART5_RxHandler(UART_HandleTypeDef *huart,uint16_t Size);

static void USER_USART2_RxHandler(UART_HandleTypeDef *huart,uint16_t Size);

static void USER_USART3_RxHandler(UART_HandleTypeDef *huart,uint16_t Size);

static void USART_RxDMA_MultiBuffer_Init(UART_HandleTypeDef *, uint32_t *, uint32_t *, uint32_t );

static void USART_RxDMA_MultiBuffer_Init(UART_HandleTypeDef *huart, uint32_t *DstAddress, uint32_t *SecondMemAddress, uint32_t DataLength){

 huart->ReceptionType = HAL_UART_RECEPTION_TOIDLE;

 huart->RxXferSize    = DataLength;

 SET_BIT(huart->Instance->CR3,USART_CR3_DMAR);

 __HAL_UART_ENABLE_IT(huart, UART_IT_IDLE); 
		
  do{
      __HAL_DMA_DISABLE(huart->hdmarx);
  }while(((DMA_Stream_TypeDef  *)huart->hdmarx->Instance)->CR & DMA_SxCR_EN);

  /* Configure the source memory Buffer address  */
  ((DMA_Stream_TypeDef  *)huart->hdmarx->Instance)->PAR = (uint32_t)&huart->Instance->RDR;

  /* Configure the destination memory Buffer address */
  ((DMA_Stream_TypeDef  *)huart->hdmarx->Instance)->M0AR = (uint32_t)DstAddress;

  /* Configure DMA Stream destination address */
  ((DMA_Stream_TypeDef  *)huart->hdmarx->Instance)->M1AR = (uint32_t)SecondMemAddress;

  /* Configure the length of data to be transferred from source to destination */
  ((DMA_Stream_TypeDef  *)huart->hdmarx->Instance)->NDTR = DataLength;

  /* Enable double memory buffer */
  SET_BIT(((DMA_Stream_TypeDef  *)huart->hdmarx->Instance)->CR, DMA_SxCR_DBM);

  /* Enable DMA */
  __HAL_DMA_ENABLE(huart->hdmarx);	
	
	
}

void BSP_USART_Init(void){

		
	USART_RxDMA_MultiBuffer_Init(&huart1,(uint32_t *)Referee_System_Info_MultiRx_Buf[0],(uint32_t *)Referee_System_Info_MultiRx_Buf[1],REFEREE_RXFRAME_LENGTH+1);

  USART_RxDMA_MultiBuffer_Init(&huart5,(uint32_t *)SBUS_MultiRx_Buf[0],(uint32_t *)SBUS_MultiRx_Buf[1],36);
  
  USART_RxDMA_MultiBuffer_Init(&huart2,(uint32_t *)Rx_Data[0],(uint32_t *)Rx_Data[1],80);
   
	HAL_Delay(500);


}

static void USER_USART5_RxHandler(UART_HandleTypeDef *huart,uint16_t Size){

	
	
  if(((((DMA_Stream_TypeDef  *)huart->hdmarx->Instance)->CR) & DMA_SxCR_CT ) == RESET)
			{
					//Disable DMA 
					__HAL_DMA_DISABLE(huart->hdmarx);

					((DMA_Stream_TypeDef  *)huart->hdmarx->Instance)->CR |= DMA_SxCR_CT;
					/* reset the receive count */
					__HAL_DMA_SET_COUNTER(huart->hdmarx,SBUS_RX_BUF_NUM);

					if(Size == RC_FRAME_LENGTH)
					{
						SBUS_TO_RC(SBUS_MultiRx_Buf[0],&remote_ctrl);
					}
					
			}
			/* Current memory buffer used is Memory 1 */
			else
			{
					//Disable DMA 
					__HAL_DMA_DISABLE(huart->hdmarx);
				
					((DMA_Stream_TypeDef  *)huart->hdmarx->Instance)->CR &= ~(DMA_SxCR_CT);
				
					/* reset the receive count */
					__HAL_DMA_SET_COUNTER(huart->hdmarx,SBUS_RX_BUF_NUM);

					if(Size == RC_FRAME_LENGTH)
					{
						SBUS_TO_RC(SBUS_MultiRx_Buf[1],&remote_ctrl);
					}
					
					
			}
			
}

static void USER_USART1_RxHandler(UART_HandleTypeDef *huart,uint16_t Size){


  if(((((DMA_Stream_TypeDef  *)huart->hdmarx->Instance)->CR) & DMA_SxCR_CT ) == RESET)
	{
		
					__HAL_DMA_DISABLE(huart->hdmarx);

					((DMA_Stream_TypeDef  *)huart->hdmarx->Instance)->CR |= DMA_SxCR_CT;
				
  				__HAL_DMA_SET_COUNTER(huart->hdmarx,16);

				  if(Size >= 10){
						
						  Referee_System_Frame_Update(Referee_System_Info_MultiRx_Buf[0]);
				
				      memset(Referee_System_Info_MultiRx_Buf[0],0,REFEREE_RXFRAME_LENGTH);

				      __HAL_DMA_SET_COUNTER(huart->hdmarx,REFEREE_RXFRAME_LENGTH+1);
          }
					
					
	}
	else
	{
					__HAL_DMA_DISABLE(huart->hdmarx);
				
					((DMA_Stream_TypeDef  *)huart->hdmarx->Instance)->CR &= ~(DMA_SxCR_CT);
				

		    if(Size >= 10){
        
			   Referee_System_Frame_Update(Referee_System_Info_MultiRx_Buf[0]);
				
				 memset(Referee_System_Info_MultiRx_Buf[0],0,REFEREE_RXFRAME_LENGTH);

				 __HAL_DMA_SET_COUNTER(huart->hdmarx,REFEREE_RXFRAME_LENGTH+1);
      }
					
					
	}
  



}

static void USER_USART2_RxHandler(UART_HandleTypeDef *huart,uint16_t Size){

    if(((((DMA_Stream_TypeDef  *)huart->hdmarx->Instance)->CR) & DMA_SxCR_CT ) == RESET)
			{
					//Disable DMA 
					__HAL_DMA_DISABLE(huart->hdmarx);

					((DMA_Stream_TypeDef  *)huart->hdmarx->Instance)->CR |= DMA_SxCR_CT;
					/* reset the receive count */
				
  				__HAL_DMA_SET_COUNTER(huart->hdmarx,80);

					if(Size == 40)
					{
//						UART_485_COMMUNICATE.Yaw_int[0] = Rx_Data[0][0];
//						UART_485_COMMUNICATE.Yaw_int[1] = Rx_Data[0][1];
//						UART_485_COMMUNICATE.Yaw_int[2] = Rx_Data[0][2];
//						UART_485_COMMUNICATE.Yaw_int[3] = Rx_Data[0][3];
//            remote_ctrl.rc.s[0]=(Rx_Data[0][4] &0x07);
//						remote_ctrl.rc.s[1]=((Rx_Data[0][4] &0x38) >> 3);
//						remote_ctrl.rc.ch[0]=(Rx_Data[0][6]<<8) | Rx_Data[0][5];
//						remote_ctrl.rc.ch[1]=(Rx_Data[0][8]<<8) | Rx_Data[0][7];
//						remote_ctrl.rc.ch[2]=(Rx_Data[0][10]<<8) | Rx_Data[0][9];
//						remote_ctrl.rc.ch[3]=(Rx_Data[0][12]<<8) | Rx_Data[0][11];
//						remote_ctrl.rc.ch[4]=(Rx_Data[0][14]<<8) | Rx_Data[0][13];
//                  
//						UART_485_COMMUNICATE.Yaw_int_gyro[0] = Rx_Data[0][15];
//						UART_485_COMMUNICATE.Yaw_int_gyro[1] = Rx_Data[0][16];
//						UART_485_COMMUNICATE.Yaw_int_gyro[2] = Rx_Data[0][17];
//						UART_485_COMMUNICATE.Yaw_int_gyro[3] = Rx_Data[0][18];
//						
//						UART_485_COMMUNICATE.Minipc_int[0]=Rx_Data[0][19];
//						UART_485_COMMUNICATE.Minipc_int[1]=Rx_Data[0][20];
//						UART_485_COMMUNICATE.Minipc_int[2]=Rx_Data[0][21];
//						UART_485_COMMUNICATE.Minipc_int[3]=Rx_Data[0][22];
//						UART_485_COMMUNICATE.navagation_x_init[0]=Rx_Data[0][23];
//						UART_485_COMMUNICATE.navagation_x_init[1]=Rx_Data[0][24];
//						UART_485_COMMUNICATE.navagation_x_init[2]=Rx_Data[0][25];
//						UART_485_COMMUNICATE.navagation_x_init[3]=Rx_Data[0][26];
//						
//						UART_485_COMMUNICATE.navagation_y_init[0]=Rx_Data[0][27];
//						UART_485_COMMUNICATE.navagation_y_init[1]=Rx_Data[0][28];
//						UART_485_COMMUNICATE.navagation_y_init[2]=Rx_Data[0][29];
//						UART_485_COMMUNICATE.navagation_y_init[3]=Rx_Data[0][30];
//						
//						UART_485_COMMUNICATE.navagation_z_init[0]=Rx_Data[0][31];
//						UART_485_COMMUNICATE.navagation_z_init[1]=Rx_Data[0][32];
//						UART_485_COMMUNICATE.navagation_z_init[2]=Rx_Data[0][33];
//						UART_485_COMMUNICATE.navagation_z_init[3]=Rx_Data[0][34];
//						UART_485_COMMUNICATE.fire=Rx_Data[0][35];
//						UART_485_COMMUNICATE.distance_int[0]=Rx_Data[0][36];
//						UART_485_COMMUNICATE.distance_int[1]=Rx_Data[0][37];
//						UART_485_COMMUNICATE.distance_int[2]=Rx_Data[0][38];
//						UART_485_COMMUNICATE.distance_int[3]=Rx_Data[0][39];
//						
//						
//						
//						UART_485_COMMUNICATE.Minipc_yaw=bit8TOfloat32_commit(UART_485_COMMUNICATE.Minipc_int); 
//						UART_485_COMMUNICATE.yaw_angle = bit8TOfloat32_commit(UART_485_COMMUNICATE.Yaw_int); 
//						UART_485_COMMUNICATE.Yaw_Gyro  = bit8TOfloat32_commit(UART_485_COMMUNICATE.Yaw_int_gyro); 
//						Navagation.Vx=bit8TOfloat32_commit(UART_485_COMMUNICATE.navagation_x_init);
//						Navagation.Vy=bit8TOfloat32_commit(UART_485_COMMUNICATE.navagation_y_init);
//						Navagation.Vz=bit8TOfloat32_commit(UART_485_COMMUNICATE.navagation_z_init);
//						UART_485_COMMUNICATE.distance=bit8TOfloat32_commit(UART_485_COMMUNICATE.distance_int);
					}
					
					
			}
			/* Current memory buffer used is Memory 1 */
			else
			{
					//Disable DMA 
					__HAL_DMA_DISABLE(huart->hdmarx);
				
					 ((DMA_Stream_TypeDef  *)huart->hdmarx->Instance)->CR &= ~(DMA_SxCR_CT);
				
					/* reset the receive count */
					__HAL_DMA_SET_COUNTER(huart->hdmarx,80);

					if(Size == 40)
					{
						  		  
						
//            UART_485_COMMUNICATE.Yaw_int[0] = Rx_Data[0][0];
//						UART_485_COMMUNICATE.Yaw_int[1] = Rx_Data[1][1];
//						UART_485_COMMUNICATE.Yaw_int[2] = Rx_Data[1][2];
//						UART_485_COMMUNICATE.Yaw_int[3] = Rx_Data[1][3];
//            remote_ctrl.rc.s[0]=(Rx_Data[1][4] &0x07);
//						remote_ctrl.rc.s[1]=((Rx_Data[1][4] &0x38) >> 3);
//						remote_ctrl.rc.ch[0]=(Rx_Data[1][6]<<8) | Rx_Data[1][5];
//						remote_ctrl.rc.ch[1]=(Rx_Data[1][8]<<8) | Rx_Data[1][7];
//						remote_ctrl.rc.ch[2]=(Rx_Data[1][10]<<8) | Rx_Data[1][9];
//						remote_ctrl.rc.ch[3]=(Rx_Data[1][12]<<8) | Rx_Data[1][11];
//						remote_ctrl.rc.ch[4]=(Rx_Data[1][14]<<8) | Rx_Data[1][13];
//                  
//						UART_485_COMMUNICATE.Yaw_int_gyro[0] = Rx_Data[1][15];
//						UART_485_COMMUNICATE.Yaw_int_gyro[1] = Rx_Data[1][16];
//						UART_485_COMMUNICATE.Yaw_int_gyro[2] = Rx_Data[1][17];
//						UART_485_COMMUNICATE.Yaw_int_gyro[3] = Rx_Data[1][18];
//						
//						UART_485_COMMUNICATE.Minipc_int[0]=Rx_Data[1][19];
//						UART_485_COMMUNICATE.Minipc_int[1]=Rx_Data[1][20];
//						UART_485_COMMUNICATE.Minipc_int[2]=Rx_Data[1][21];
//						UART_485_COMMUNICATE.Minipc_int[3]=Rx_Data[1][22];
//						UART_485_COMMUNICATE.navagation_x_init[0]=Rx_Data[1][23];
//						UART_485_COMMUNICATE.navagation_x_init[1]=Rx_Data[1][24];
//						UART_485_COMMUNICATE.navagation_x_init[2]=Rx_Data[1][25];
//						UART_485_COMMUNICATE.navagation_x_init[3]=Rx_Data[1][26];
//						
//						UART_485_COMMUNICATE.navagation_y_init[0]=Rx_Data[1][27];
//						UART_485_COMMUNICATE.navagation_y_init[1]=Rx_Data[1][28];
//						UART_485_COMMUNICATE.navagation_y_init[2]=Rx_Data[1][29];
//						UART_485_COMMUNICATE.navagation_y_init[3]=Rx_Data[1][30];
//						
//						UART_485_COMMUNICATE.navagation_z_init[0]=Rx_Data[1][31];
//						UART_485_COMMUNICATE.navagation_z_init[1]=Rx_Data[1][32];
//						UART_485_COMMUNICATE.navagation_z_init[2]=Rx_Data[1][33];
//						UART_485_COMMUNICATE.navagation_z_init[3]=Rx_Data[1][34];
//						UART_485_COMMUNICATE.fire=Rx_Data[1][35];
//						UART_485_COMMUNICATE.distance_int[0]=Rx_Data[1][36];
//						UART_485_COMMUNICATE.distance_int[1]=Rx_Data[1][37];
//						UART_485_COMMUNICATE.distance_int[2]=Rx_Data[1][38];
//						UART_485_COMMUNICATE.distance_int[3]=Rx_Data[1][39];
//						
//						
//						
//						UART_485_COMMUNICATE.Minipc_yaw=bit8TOfloat32_commit(UART_485_COMMUNICATE.Minipc_int); 
//						UART_485_COMMUNICATE.yaw_angle = bit8TOfloat32_commit(UART_485_COMMUNICATE.Yaw_int); 
//						UART_485_COMMUNICATE.Yaw_Gyro  = bit8TOfloat32_commit(UART_485_COMMUNICATE.Yaw_int_gyro); 
//						Navagation.Vx=bit8TOfloat32_commit(UART_485_COMMUNICATE.navagation_x_init);
//						Navagation.Vy=bit8TOfloat32_commit(UART_485_COMMUNICATE.navagation_y_init);
//						Navagation.Vz=bit8TOfloat32_commit(UART_485_COMMUNICATE.navagation_z_init);
//						UART_485_COMMUNICATE.distance=bit8TOfloat32_commit(UART_485_COMMUNICATE.distance_int);
					}
					
					
			}


}

static void USER_USART3_RxHandler(UART_HandleTypeDef *huart,uint16_t Size){




}



void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart,uint16_t Size)
{
	
	
		 if(huart == &huart1){
	
		  USER_USART1_RxHandler(huart,Size);
			
	}
	
	
	 if(huart == &huart5){
	
		//  USER_USART5_RxHandler(huart,Size);
			
	} 
	 
	 if(huart == &huart3){
	 
      USER_USART2_RxHandler(huart,Size);
			
	}
	
   huart->ReceptionType = HAL_UART_RECEPTION_TOIDLE;
	
  /* Enalbe IDLE interrupt */
  __HAL_UART_ENABLE_IT(huart, UART_IT_IDLE);
	
  /* Enable the DMA transfer for the receiver request */
  SET_BIT(huart->Instance->CR3, USART_CR3_DMAR);
	
  /* Enable DMA */
  __HAL_DMA_ENABLE(huart->hdmarx);
}












