/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : motor.c
  * @brief          : motor interfaces functions 
  * @author         : Yan Yuanbin
  * @date           : 2023/04/27
  * @version        : v1.0
  ******************************************************************************
  * @attention      : to be tested
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "motor.h"
#include "bsp_can.h"

DM_Motor_Info_Typedef GIMBAL_PITCH_Motor[GIMBAL_NUM]={
 [PITCH]={
	 .lost=1,
		 .CANx  = CAN2,
  .CANFrame.TxStdId = 0x02,
  .CANFrame.RxStdId = 0x12,
	},
			
};

DM_Motor_Info_Typedef GIMBAL_YAW_Motor[GIMBAL_NUM]={
		[YAW]={
			.lost=1,
		.CANx  = CAN1,
  .CANFrame.TxStdId = 0x01,
  .CANFrame.RxStdId = 0x11,
	
	},


};

DJI_Motor_Info_Typedef SHOOT_Motor[MOTOR_NUM]={
    [Left]={
		.CANx  = CAN2,
        .CANFrame.RxStdId=0x202,
		.Type  = DJI_M3508,		
	},
    [Right]={
		.CANx  = CAN2,
        .CANFrame.RxStdId=0x203,
		.Type  = DJI_M3508,		
	},

	[Toggle]={
		.CANx  = CAN2,
   .CANFrame.RxStdId = 0x201,
		.Type  = DJI_M2006,
	},
	
	
	
			
};


/* Private function prototypes -----------------------------------------------*/
/**
  * @brief  transform the encoder(0-8192) to anglesum(3.4E38)
  */
static float encoder_to_anglesum(Motor_GeneralInfo_Typedef *,float ,uint16_t );
/**
  * @brief  transform the encoder(0-8192) to angle(-180-180)
  */
float encoder_to_angle(Motor_GeneralInfo_Typedef *,float ,uint16_t );
/** 
  * @brief  Judge the DJI Motor state
  */
static void DJI_Motor_ErrorHandler(DJI_Motor_Info_Typedef *);

/**
  * @brief  Update the DJI motor Information
  * @param  StdId  pointer to the specifies the standard identifier.
  * @param  rxBuf  pointer to the can receive data
  * @param  DJI_Motor pointer to a DJI_Motor_Info_t structure 
  *         that contains the information of DJI motor
  * @retval None
  */
void DJI_Motor_Info_Update(uint32_t *StdId, uint8_t *rxBuf,DJI_Motor_Info_Typedef *DJI_Motor)
{
	/* check the StdId */
	if(*StdId != DJI_Motor->CANFrame.RxStdId) return;
	
	/* transforms the  general motor data */
	DJI_Motor->Data.temperature = rxBuf[6];
	DJI_Motor->Data.encoder  = ((int16_t)rxBuf[0] << 8 | (int16_t)rxBuf[1]);
	DJI_Motor->Data.velocity = ((int16_t)rxBuf[2] << 8 | (int16_t)rxBuf[3]);
	DJI_Motor->Data.current  = ((int16_t)rxBuf[4] << 8 | (int16_t)rxBuf[5]);
	
	/* Judge the motor error	*/
	DJI_Motor_ErrorHandler(DJI_Motor);

  /* update the txframe id and index */
  if(DJI_Motor->Data.Initlized != true)
  {
    if(DJI_Motor->CANFrame.RxStdId > DJI_RxFrame_MIDDLE)
    {
      DJI_Motor->CANFrame.TxStdId = DJI_TxFrame_HIGH;
      DJI_Motor->CANFrame.FrameIndex = 2*(DJI_Motor->CANFrame.RxStdId - DJI_RxFrame_MIDDLE - 0x01U);
    }
    else if(DJI_Motor->CANFrame.RxStdId > DJI_TxFrame_LOW)
    {
      DJI_Motor->CANFrame.TxStdId = DJI_TxFrame_LOW; 
      DJI_Motor->CANFrame.FrameIndex = 2*(DJI_Motor->CANFrame.RxStdId - DJI_TxFrame_LOW - 0x01U);
    }
  }
	
	/* transform the encoder to anglesum */
	switch(DJI_Motor->Type)
	{
		case DJI_GM6020:
			DJI_Motor->Data.angle = encoder_to_anglesum(&DJI_Motor->Data,1.f,8192);
		break;
	
		case DJI_M3508:
			DJI_Motor->Data.angle = encoder_to_anglesum(&DJI_Motor->Data,3591.f/187.f,8192);
		break;
		
		case DJI_M2006:
			DJI_Motor->Data.angle = encoder_to_anglesum(&DJI_Motor->Data,36.f,8192);
		break;
		
		default:break;
	}
}

/*¥Ô√Ó*/

static float uint_to_float(int x_int, float x_min, float x_max, int bits);
static int float_to_uint(float x, float x_min, float x_max, int bits);

float uint_to_float(int x_int, float x_min, float x_max, int bits)
{
    /// converts unsigned int to float, given range and number of bits ///
    float span = x_max - x_min;
    float offset = x_min;
    return ((float)x_int)*span/((float)((1<<bits)-1)) + offset;
}
	
int float_to_uint(float x, float x_min, float x_max, int bits)
{
    /// Converts a float to an unsigned int, given range and number of bits ///
    float span = x_max - x_min;
    float offset = x_min;
    return (int) ((x-offset)*((float)((1<<bits)-1))/span);
}


void DM_Motor_Info_Update(uint32_t *StdId, uint8_t *rxBuf,DM_Motor_Info_Typedef *DM_Motor)
{
	/* check the StdId */
	if(*StdId != DM_Motor->CANFrame.RxStdId) return;
	
	/* transforms the  general motor data */
	DM_Motor->Data.error=rxBuf[0]>>4;
	DM_Motor->Data.angle=rxBuf[1]<<8 | rxBuf[2];
	DM_Motor->Data.velocity=rxBuf[3]<<4 | rxBuf[4]>>4;
	DM_Motor->Data.current=(rxBuf[4]&0xF)<<8 | rxBuf[5];
	DM_Motor->Online_cnt = 250;
	DM_Motor->lost = 0;
	if(DM_Motor->CANFrame.TxStdId == 0x02){
		
	DM_Motor->Data.current=uint_to_float(DM_Motor->Data.current,-10.f,10.f,12);
	DM_Motor->Data.angle=RadiansToDegrees*uint_to_float(DM_Motor->Data.angle ,-3.141593f,3.141593f,16);
	DM_Motor->Data.velocity=uint_to_float(DM_Motor->Data.velocity, -30.f,30.f,12);	
	DM_Motor->Data.mos_temperature=rxBuf[6];
	DM_Motor->Data.temperature=rxBuf[7];
		
	}else if(DM_Motor->CANFrame.TxStdId == 0x01){
		
	DM_Motor->Data.current=uint_to_float(DM_Motor->Data.current,-10.f,10.f,12);
	DM_Motor->Data.angle=RadiansToDegrees*uint_to_float(DM_Motor->Data.angle ,-3.141593f,3.141593f,16);
	DM_Motor->Data.velocity=uint_to_float(DM_Motor->Data.velocity, -45.f,45.f,12);
	DM_Motor->Data.mos_temperature=rxBuf[6];
	DM_Motor->Data.temperature=rxBuf[7];
	
	
	}
	
	
}

void DM_Motor_Enable(CAN_TxFrameTypeDef *CAN_TxFrame){
   CAN_TxFrame->Data[0] = 0xFF;
   CAN_TxFrame->Data[1] = 0xFF;
   CAN_TxFrame->Data[2] = 0xFF;
   CAN_TxFrame->Data[3] = 0xFF;
   CAN_TxFrame->Data[4] = 0xFF;
   CAN_TxFrame->Data[5] = 0xFF;
   CAN_TxFrame->Data[6] = 0xFF;
	 CAN_TxFrame->Data[7] = 0xFC;
	 USER_CAN_TxMessage(CAN_TxFrame);
}

void DM_Motor_CAN_Send(CAN_TxFrameTypeDef *CAN_TxFrame,float Postion, float Velocity, float KP, float KD, float Torque){
   static uint16_t Postion_Tmp,Velocity_Tmp,Torque_Tmp,KP_Tmp,KD_Tmp;
   
	if(CAN_TxFrame->header.StdId == 0x02){
    Postion_Tmp  =  float_to_uint(Postion,-3.141593f,3.141593f,16) ;
    Velocity_Tmp =  float_to_uint(Velocity,-30.f,30.f,12);
	  KP_Tmp = float_to_uint(KP,0,500.f,12);
	  KD_Tmp = float_to_uint(KD,0,5.f,12);
    Torque_Tmp = float_to_uint(Torque,-10.f,10.f,12);
	}else	if(CAN_TxFrame->header.StdId == 0x01){
	
    Postion_Tmp  =  float_to_uint(Postion,-3.141593f,3.141593f,16) ;
    Velocity_Tmp =  float_to_uint(Velocity,-45.f,45.f,12);
	  KP_Tmp = float_to_uint(KP,0,500.f,12);
	  KD_Tmp = float_to_uint(KD,0,5.f,12);
    Torque_Tmp = float_to_uint(Torque,-10.f,10.f,12);
	
	}
	 CAN_TxFrame->Data[0] = (uint8_t)(Postion_Tmp>>8);
	 CAN_TxFrame->Data[1] = (uint8_t)(Postion_Tmp);
	 CAN_TxFrame->Data[2] = (uint8_t)(Velocity_Tmp>>4);
	 CAN_TxFrame->Data[3] = (uint8_t)((Velocity_Tmp&0x0F)<<4) | (uint8_t)(KP_Tmp>>8);
	 CAN_TxFrame->Data[4] = (uint8_t)(KP_Tmp);
	 CAN_TxFrame->Data[5] = (uint8_t)(KD_Tmp>>4);
	 CAN_TxFrame->Data[6] = (uint8_t)((KD_Tmp&0x0F)<<4) | (uint8_t)(Torque_Tmp>>8);
	 CAN_TxFrame->Data[7] = (uint8_t)(Torque_Tmp);
   USER_CAN_TxMessage(CAN_TxFrame);
}


void DM_Motor_DisEnable(CAN_TxFrameTypeDef *CAN_TxFrame){
   CAN_TxFrame->Data[0] = 0xFF;
   CAN_TxFrame->Data[1] = 0xFF;
   CAN_TxFrame->Data[2] = 0xFF;
   CAN_TxFrame->Data[3] = 0xFF;
   CAN_TxFrame->Data[4] = 0xFF;
   CAN_TxFrame->Data[5] = 0xFF;
   CAN_TxFrame->Data[6] = 0xFF;
	 CAN_TxFrame->Data[7] = 0xFD;
	 USER_CAN_TxMessage(CAN_TxFrame);
}

//------------------------------------------------------------------------------

/**
  * @brief  Update the RMD motor Information
  * @param  StdId  pointer to the specifies the standard identifier.
  * @param  rxBuf  pointer to the can receive data
  * @param  RMD_Motor pointer to a RMD_L9025_Info_Typedef structure that contains the information of RMD motor
  * @retval None
  */
void RMD_Motor_Info_Update(uint32_t *StdId, uint8_t *rxBuf,RMD_L9025_Info_Typedef *RMD_Motor)
{
	/* Judge the StdId */
	if(*StdId != RMD_Motor->CANFrame.RxStdId)
  {
    return;
  }

  /* Update the receive order */
	RMD_Motor->order = rxBuf[0];
	
	/* transforms the  general motor data */
	RMD_Motor->Data.temperature = rxBuf[1];
	RMD_Motor->Data.current  = ((int16_t)(rxBuf[2]) | (int16_t)(rxBuf[3]<<8));
	RMD_Motor->Data.velocity = ((int16_t)(rxBuf[4]) | (int16_t)(rxBuf[5]<<8));
	RMD_Motor->Data.encoder  = ((int16_t)(rxBuf[6]) | (int16_t)(rxBuf[7]<<8));

	/* transform the encoder to anglesum */
	switch(RMD_Motor->Type)
  {
    case RMD_L9025:
      RMD_Motor->Data.angle = encoder_to_anglesum(&RMD_Motor->Data,1.f,32768);
    break;

    default:break;
  }
}
//------------------------------------------------------------------------------

/**
  * @brief  transform the encoder(0-8192) to anglesum(3.4E38)
  * @param  *Info        pointer to a Motor_GeneralInfo_Typedef structure that 
	*					             contains the infomation for the specified motor
  * @param  torque_ratio the specified motor torque ratio
  * @param  MAXencoder   the specified motor max encoder number
  * @retval anglesum
  */
static float encoder_to_anglesum(Motor_GeneralInfo_Typedef *Info,float torque_ratio,uint16_t MAXencoder)
{
  float res1 = 0,res2 =0;
  
  if(Info == NULL) return 0;
  
  /* Judge the motor Initlized */
  if(Info->Initlized != true)
  {
    /* update the last encoder */
    Info->last_encoder = Info->encoder;

    /* reset the angle */
    Info->angle = 0;

    /* Set the init flag */
    Info->Initlized = true;
  }
  
  /* get the possiable min encoder err */
  if(Info->encoder < Info->last_encoder)
  {
      res1 = Info->encoder - Info->last_encoder + MAXencoder;
  }
  else if(Info->encoder > Info->last_encoder)
  {
      res1 = Info->encoder - Info->last_encoder - MAXencoder;
  }
  res2 = Info->encoder - Info->last_encoder;
  
  /* update the last encoder */
  Info->last_encoder = Info->encoder;
  
  /* transforms the encoder data to tolangle */
	if(fabsf(res1) > fabsf(res2))
	{
		Info->angle += (float)res2/(MAXencoder*torque_ratio)*360.f;
	}
	else
	{
		Info->angle += (float)res1/(MAXencoder*torque_ratio)*360.f;
	}
  
  return Info->angle;
}
//------------------------------------------------------------------------------

/**
  * @brief  float loop constrain
  * @param  Input    the specified variables
  * @param  minValue minimum number of the specified variables
  * @param  maxValue maximum number of the specified variables
  * @retval variables
  */
static float f_loop_constrain(float Input, float minValue, float maxValue)
{
  if (maxValue < minValue)
  {
    return Input;
  }
  
  float len = maxValue - minValue;    

  if (Input > maxValue)
  {
      do{
          Input -= len;
      }while (Input > maxValue);
  }
  else if (Input < minValue)
  {
      do{
          Input += len;
      }while (Input < minValue);
  }
  return Input;
}
//------------------------------------------------------------------------------

/**
  * @brief  transform the encoder(0-8192) to angle(-180-180)
  * @param  *Info        pointer to a Motor_GeneralInfo_Typedef structure that 
	*					             contains the infomation for the specified motor
  * @param  torque_ratio the specified motor torque ratio
  * @param  MAXencoder   the specified motor max encoder number
  * @retval angle
  */
float encoder_to_angle(Motor_GeneralInfo_Typedef *Info,float torque_ratio,uint16_t MAXencoder)
{	
  float encoder_err = 0.f;
  
  /* check the motor init */
  if(Info->Initlized != true)
  {
    /* update the last encoder */
    Info->last_encoder = Info->encoder;

    /* reset the angle */
    Info->angle = Info->encoder/(MAXencoder*torque_ratio)*360.f;

    /* config the init flag */
    Info->Initlized = true;
  }
  
  encoder_err = Info->encoder - Info->last_encoder;
  
  /* 0 -> MAXencoder */		
  if(encoder_err > MAXencoder*0.5f)
  {
    Info->angle += (float)(encoder_err - MAXencoder)/(MAXencoder*torque_ratio)*360.f;
  }
  /* MAXencoder-> 0 */		
  else if(encoder_err < -MAXencoder*0.5f)
  {
    Info->angle += (float)(encoder_err + MAXencoder)/(MAXencoder*torque_ratio)*360.f;
  }
  else
  {
    Info->angle += (float)(encoder_err)/(MAXencoder*torque_ratio)*360.f;
  }
  
  /* update the last encoder */
  Info->last_encoder = Info->encoder;
  
  /* loop constrain */
  Info->angle = f_loop_constrain(Info->angle,-180.f,180.f);

  return Info->angle;
}
//------------------------------------------------------------------------------

/** 
  * @brief  Judge the DJI Motor state
  * @param  *DJI_Motor pointer to a DJI_Motor_Info_Typedef structure that contains
  *                    the configuration information for the specified motor.  
  * @retval None
  */
static void DJI_Motor_ErrorHandler(DJI_Motor_Info_Typedef *DJI_Motor)
{
	/* Judge the DJI motor temperature */
	if(DJI_Motor->Data.temperature > 80)
	{
    DJI_Motor->ERRORHandler.ErrorCount++;

    if(DJI_Motor->ERRORHandler.ErrorCount > 200)
    {
      DJI_Motor->ERRORHandler.Status = MOTOR_OVER_TEMPERATURE;
      DJI_Motor->ERRORHandler.ErrorCount = 0;
    }
	}
  else
	{
    DJI_Motor->ERRORHandler.ErrorCount = 0;	
	}
}
//------------------------------------------------------------------------------



