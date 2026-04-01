#include "CanTX_Task.h"
#include "cmsis_os.h"
#include "Shoot_Task.h"
#include "Gimbal_Task.h"
#include "Comm_Task.h"



CanTX_Info_Typedef CAN2_200_Info;
CanTX_Info_Typedef CAN1_1ff_Info;
//CanTX_Info_Typedef CAN2_1ff_Info;
CanTX_Info_Typedef CAN1_100_Info;

static void CanTX(void );
 void CanTX_Task(void const * argument)
{
  /* USER CODE BEGIN CanTX_Task */
  /* Infinite loop */
  for(;;)
  {
	  CanTX();
    osDelay(1);
  }
  /* USER CODE END CanTX_Task */
}



void CanTX(void )
	{
	
		     CAN2_200_Info.TX[0]=(uint8_t)(Shoot_Info.Output[SL]>>8);
             CAN2_200_Info.TX[1]=(uint8_t)(Shoot_Info.Output[SL]);
             CAN2_200_Info.TX[2]=(uint8_t)(Shoot_Info.Output[SR]>>8);
             CAN2_200_Info.TX[3]=(uint8_t)(Shoot_Info.Output[SR]);
             CAN2_200_Info.TX[4]=(uint8_t)(Shoot_Info.Output[Toggle]>>8);
             CAN2_200_Info.TX[5]=(uint8_t)(Shoot_Info.Output[Toggle]);
             USER_CAN_TxMessage(CAN2,0X200,CAN2_200_Info.TX,8);	              
			
             
		     CAN1_1ff_Info.TX[0]=(uint8_t)(Gimbal_Info.Output[YAW]>>8);
		     CAN1_1ff_Info.TX[1]=(uint8_t)(Gimbal_Info.Output[YAW]);		
			 CAN1_1ff_Info.TX[2]=(uint8_t)(Gimbal_Info.Output[PITCH]>>8);
			 CAN1_1ff_Info.TX[3]=(uint8_t)(Gimbal_Info.Output[PITCH]);
             USER_CAN_TxMessage(CAN1,0x1ff,CAN1_1ff_Info.TX,8);
			
		
		
		
//		  	 CAN2_1ff_Info.TX[6]=(uint8_t)(Shoot_Info.Output[Toggle]>>8);
//		   	 CAN2_1ff_Info.TX[7]=(uint8_t)(Shoot_Info.Output[Toggle]);
// 
//		     USER_CAN_TxMessage(CAN2,0x1ff,CAN2_1ff_Info.TX,8);
			
			
		     CAN1_100_Info.TX[0]=(uint8_t)(Comm_Info.Output[0]>>8);
			 CAN1_100_Info.TX[1]=(uint8_t)(Comm_Info.Output[0]);
			 CAN1_100_Info.TX[2]=(uint8_t)(Comm_Info.Output[1]>>8);
		     CAN1_100_Info.TX[3]=(uint8_t)(Comm_Info.Output[1]);
			 CAN1_100_Info.TX[4]=(uint8_t)(Comm_Info.Output[2]>>8);
		     CAN1_100_Info.TX[5]=(uint8_t)(Comm_Info.Output[2]);
			 
			 USER_CAN_TxMessage(CAN1,0x100,CAN1_100_Info.TX,8);
			 


	}


	