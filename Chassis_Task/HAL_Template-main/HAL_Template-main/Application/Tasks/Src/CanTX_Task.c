#include "cmsis_os.h"
#include "CanTX_Task.h"


CanTX_Info_Typedef CAN2_200_Info;

static void CanTX(void);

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
	
		     CAN2_200_Info.TX[0]=(uint8_t)(Chassis_Info.Output[LF]>>8);
             CAN2_200_Info.TX[1]=(uint8_t)(Chassis_Info.Output[LF]);
             CAN2_200_Info.TX[2]=(uint8_t)(Chassis_Info.Output[LB]>>8);
             CAN2_200_Info.TX[3]=(uint8_t)(Chassis_Info.Output[LB]);
             CAN2_200_Info.TX[4]=(uint8_t)(Chassis_Info.Output[RB]>>8);
             CAN2_200_Info.TX[5]=(uint8_t)(Chassis_Info.Output[RB]);
			 CAN2_200_Info.TX[6]=(uint8_t)(Chassis_Info.Output[RF]>>8);
             CAN2_200_Info.TX[7]=(uint8_t)(Chassis_Info.Output[RF]);
             USER_CAN_TxMessage(CAN2,0X200,CAN2_200_Info.TX,8);	              
			
			 


	}


	