/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : motor.c
  * @brief          : motor interfaces functions 
  * @author         : GrassFan Wang
  * @date           : 2025/01/22
  * @version        : v1.0
  ******************************************************************************
  * @attention      : to be tested
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "motor.h"

DJI_Motor_Info_Typedef Chassis_Motor[Chassis_Motor_NUM]=
{
  [LB]=
  {
     .Type=DJI_M3508,
     .CANFrame.TxStdId=0x200,
     .CANFrame.RxStdId=0x201,
    
  },

  [LF]=
  {
  	.Type=DJI_M3508,
     .CANFrame.TxStdId=0x200,
     .CANFrame.RxStdId=0x202,


  },
  [RF]=
  {
  	.Type=DJI_M3508,
     .CANFrame.TxStdId=0x200,
     .CANFrame.RxStdId=0x203,


  },
  [RB]=
  {
  	.Type=DJI_M3508,
     .CANFrame.TxStdId=0x200,
     .CANFrame.RxStdId=0x204,


  },

};



DJI_Motor_Info_Typedef Gimbal_Motor[Gimbal_Motor_NUM]=
{
 
  [Yaw]=
  
  {
  
  .Type=DJI_GM6020,
  .CANFrame.RxStdId = 0x205,
  .CANFrame.TxStdId = 0x1FF,

 },

};





/* Private function prototypes -----------------------------------------------*/
/**
  * @brief  编码器值转化为角度(累加 无范围)
  */
static float DJI_Motor_Encoder_To_Anglesum(DJI_Motor_GeneralInfo_Typedef *,float ,uint16_t );
/**
  * @brief  编码器值转化为角度(范围正负180度)
  */
static float DJI_Motor_Encoder_To_Angle(DJI_Motor_GeneralInfo_Typedef *,float ,uint16_t );

float F_Loop_Constrain(float Input, float Min_Value, float Max_Value);
/** 
  * @brief  Judge the DJI Motor state
  */
static float uint_to_float(int X_int, float X_min, float X_max, int Bits);

static int float_to_uint(float x, float x_min, float x_max, int bits);

static void DJI_Motor_ErrorHandler(DJI_Motor_Info_Typedef *);

/**
  * @brief  Update the DJI motor Information
  * @param  StdId  pointer to the specifies the standard identifier.
  * @param  Rx_Buf  pointer to the can receive data
  * @param  DJI_Motor pointer to a DJI_Motor_Info_t structure 
  *         that contains the information of DJI motor
  * @retval None
  */
void DJI_Motor_Info_Update(uint32_t *StdId, uint8_t *Rx_Buf,DJI_Motor_Info_Typedef *DJI_Motor)
{
	/* check the StdId */
	if(*StdId != DJI_Motor->CANFrame.RxStdId) return;
	
	/* transforms the  general motor data */
	DJI_Motor->Data.Temperature = Rx_Buf[6];
	DJI_Motor->Data.Encoder  = ((int16_t)Rx_Buf[0] << 8 | (int16_t)Rx_Buf[1]);
	DJI_Motor->Data.Velocity = ((int16_t)Rx_Buf[2] << 8 | (int16_t)Rx_Buf[3]);
	DJI_Motor->Data.Current  = ((int16_t)Rx_Buf[4] << 8 | (int16_t)Rx_Buf[5]);
	/* Judge the motor error	*/
	DJI_Motor_ErrorHandler(DJI_Motor);
	
	/* transform the Encoder to angle */
	switch(DJI_Motor->Type)
	{
		case DJI_GM6020:

		DJI_Motor->Data.Angle = DJI_Motor_Encoder_To_Angle(&DJI_Motor->Data,1.f,8192); //6020电机减速比为1:1 拥有绝对位置
		break;
	
		case DJI_M3508:
			DJI_Motor->Data.Angle = DJI_Motor_Encoder_To_Angle(&DJI_Motor->Data,3591.f/187.f,8192);
		break;
		
		case DJI_M2006:
			DJI_Motor->Data.Angle = DJI_Motor_Encoder_To_Angle(&DJI_Motor->Data,36.f,8192);
		break;
		
		default:break;
	}
}
//------------------------------------------------------------------------------

/**
  * @brief  float loop constrain
  * @param  Input    the specified variables
  * @param  minValue minimum number of the specified variables
  * @param  maxValue maximum number of the specified variables
  * @retval variables
  */
/**
 * @brief  对输入的浮点数进行循环约束，使其值处于指定的最小值和最大值之间。
 * @param  Input    待约束的输入变量。
 * @param  Min_Value 输入变量允许的最小值。
 * @param  Max_Value 输入变量允许的最大值。
 * @retval 约束后的变量值。
 */
float F_Loop_Constrain(float Input, float Min_Value, float Max_Value)
{
  // 检查最大值是否小于最小值，如果是则不进行约束，直接返回输入值
  if (Max_Value < Min_Value)
  {
    return Input;
  }
  
  // 计算最大值和最小值之间的差值
  float len = Max_Value - Min_Value;    

  // 如果输入值大于最大值，则通过循环不断减去差值，直到输入值小于等于最大值
  if (Input > Max_Value)
  {
      do{
          Input -= len;
      }while (Input > Max_Value);
  }
  // 如果输入值小于最小值，则通过循环不断加上差值，直到输入值大于等于最小值
  else if (Input < Min_Value)
  {
      do{
          Input += len;
      }while (Input < Min_Value);
  }
  // 返回约束后的输入值
  return Input;
}

//------------------------------------------------------------------------------
/**
  * @brief  transform the Encoder(0-8192) to anglesum(3.4E38)
  * @param  *Info        pointer to a Motor_GeneralInfo_Typedef structure that 
	*					             contains the infomation for the specified motor
  * @param  torque_ratio the specified motor torque ratio
  * @param  MAXEncoder   the specified motor max Encoder number
  * @retval anglesum
  */
static float DJI_Motor_Encoder_To_Anglesum(DJI_Motor_GeneralInfo_Typedef *Info,float Torque_Ratio,uint16_t MAXEncoder)
{
  float res1 = 0,res2 =0;
  
  if(Info == NULL) return 0;
  
  /* Judge the motor Initlized */
  if(Info->Initlized != true)
  {
    /* update the last Encoder */
    Info->Last_Encoder = Info->Encoder;

    /* reset the angle */
    Info->Angle = 0;

    /* Set the init flag */
    Info->Initlized = true;
  }
  
  /* get the possiable min Encoder err */
  if(Info->Encoder < Info->Last_Encoder)
  {
      res1 = Info->Encoder - Info->Last_Encoder + MAXEncoder;
  }
  else if(Info->Encoder > Info->Last_Encoder)
  {
      res1 = Info->Encoder - Info->Last_Encoder - MAXEncoder;
  }
  res2 = Info->Encoder - Info->Last_Encoder;
  
  /* update the last Encoder */
  Info->Last_Encoder = Info->Encoder;
  
  /* transforms the Encoder data to tolangle */
	if(fabsf(res1) > fabsf(res2))
	{
		Info->Angle += (float)res2/(MAXEncoder*Torque_Ratio)*360.f;
	}
	else
	{
		Info->Angle += (float)res1/(MAXEncoder*Torque_Ratio)*360.f;
	}
  
  return Info->Angle;
}
//------------------------------------------------------------------------------

/**
  * @brief  transform the Encoder(0-8192) to angle(-180-180)
  * @param  *Info        pointer to a Motor_GeneralInfo_Typedef structure that 
	*					             contains the infomation for the specified motor
  * @param  torque_ratio the specified motor torque ratio
  * @param  MAXEncoder   the specified motor max Encoder number
  * @retval angle
  */
float DJI_Motor_Encoder_To_Angle(DJI_Motor_GeneralInfo_Typedef *Info,float torque_ratio,uint16_t MAXEncoder)
{	
  float Encoder_Err = 0.f;
  
  /* check the motor init */
  if(Info->Initlized != true)
  {
    /* update the last Encoder */
    Info->Last_Encoder = Info->Encoder;

    /* reset the angle */
    Info->Angle = Info->Encoder/(MAXEncoder*torque_ratio)*360.f;

    /* config the init flag */
    Info->Initlized = true;
  }
  
  Encoder_Err = Info->Encoder - Info->Last_Encoder;
  
  /* 0 -> MAXEncoder */		
  if(Encoder_Err > MAXEncoder*0.5f)
  {
    Info->Angle += (float)(Encoder_Err - MAXEncoder)/(MAXEncoder*torque_ratio)*360.f;
  }
  /* MAXEncoder-> 0 */		
  else if(Encoder_Err < -MAXEncoder*0.5f)
  {
    Info->Angle += (float)(Encoder_Err + MAXEncoder)/(MAXEncoder*torque_ratio)*360.f;
  }
  else
  {
    Info->Angle += (float)(Encoder_Err)/(MAXEncoder*torque_ratio)*360.f;
  }
  
  /* update the last Encoder */
  Info->Last_Encoder = Info->Encoder;
  
  /* loop constrain */
  Info->Angle = F_Loop_Constrain(Info->Angle,-180.f,180.f);

  return Info->Angle;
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
	if(DJI_Motor->Data.Temperature > 80)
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


void DM_Motor_Command(CAN_TxFrame_TypeDef *CAN_TxFrame,DM_Motor_Info_Typedef *DM_Motor,uint8_t CMD)
{

	 CAN_TxFrame->header.StdId = DM_Motor->CANFrame.RxStdId;
  	
	 CAN_TxFrame->Data[0] = 0xFF;
   CAN_TxFrame->Data[1] = 0xFF;
 	 CAN_TxFrame->Data[2] = 0xFF;
	 CAN_TxFrame->Data[3] = 0xFF;
	 CAN_TxFrame->Data[4] = 0xFF;
	 CAN_TxFrame->Data[5] = 0xFF;
	 CAN_TxFrame->Data[6] = 0xFF;
	
	 switch(CMD){
		 
		  case Motor_Enable :
	        CAN_TxFrame->Data[7] = 0xFC; 
	    break;
      
			case Motor_Disable :
	        CAN_TxFrame->Data[7] = 0xFD; 
      break;
      
			case Motor_Save_Zero_Position :
	        CAN_TxFrame->Data[7] = 0xFE; 
			break;
			
			default:
	    break;   
	}
	
   USER_CAN_TxMessage(CAN_TxFrame);

}

/**
  * @brief  CAN Transmit DM motor Information
  * @param  *CAN_TxFrame  pointer to the CAN_TxFrame_TypeDef.
  * @param  *DM_Motor  pointer to the DM_Motor
  * @param  Postion Velocity KP KD Torgue 
  * @retval None
  */
void DM_Motor_CAN_TxMessage(CAN_TxFrame_TypeDef *CAN_TxFrame,DM_Motor_Info_Typedef *DM_Motor,float Postion, float Velocity, float KP, float KD, float Torque){
	
   if(DM_Motor->Control_Mode == MIT){
		 
		 uint16_t Postion_Tmp,Velocity_Tmp,Torque_Tmp,KP_Tmp,KD_Tmp;
		 
		 Postion_Tmp  =  float_to_uint(Postion, -DM_Motor->Param_Range.P_MAX,DM_Motor->Param_Range.P_MAX,16) ;
		 Velocity_Tmp =  float_to_uint(Velocity,-DM_Motor->Param_Range.V_MAX,DM_Motor->Param_Range.V_MAX,12);
		 Torque_Tmp   =  float_to_uint(Torque,  -DM_Motor->Param_Range.T_MAX,DM_Motor->Param_Range.T_MAX,12);
		 KP_Tmp = float_to_uint(KP,0,500,12);
		 KD_Tmp = float_to_uint(KD,0,5,12);
		
		 CAN_TxFrame->header.StdId = DM_Motor->CANFrame.TxStdId;
		 CAN_TxFrame->Data[0] = (uint8_t)(Postion_Tmp>>8);
		 CAN_TxFrame->Data[1] = (uint8_t)(Postion_Tmp);
		 CAN_TxFrame->Data[2] = (uint8_t)(Velocity_Tmp>>4);
		 CAN_TxFrame->Data[3] = (uint8_t)((Velocity_Tmp&0x0F)<<4) | (uint8_t)(KP_Tmp>>8);
		 CAN_TxFrame->Data[4] = (uint8_t)(KP_Tmp);
		 CAN_TxFrame->Data[5] = (uint8_t)(KD_Tmp>>4);
		 CAN_TxFrame->Data[6] = (uint8_t)((KD_Tmp&0x0F)<<4) | (uint8_t)(Torque_Tmp>>8);
		 CAN_TxFrame->Data[7] = (uint8_t)(Torque_Tmp);

	}else if(DM_Motor->Control_Mode == POSITION_VELOCITY){
	
		 uint8_t *Postion_Tmp,*Velocity_Tmp;
		
		 Postion_Tmp  = (uint8_t*) & Postion;
		 Velocity_Tmp = (uint8_t*) & Velocity;
		
	     CAN_TxFrame->header.StdId = DM_Motor->CANFrame.TxStdId;
		 CAN_TxFrame->Data[0] = *(Postion_Tmp);
		 CAN_TxFrame->Data[1] = *(Postion_Tmp + 1);
		 CAN_TxFrame->Data[2] = *(Postion_Tmp + 2);
		 CAN_TxFrame->Data[3] = *(Postion_Tmp + 3);
	   CAN_TxFrame->Data[4] = *(Velocity_Tmp);
		 CAN_TxFrame->Data[5] = *(Velocity_Tmp + 1);
		 CAN_TxFrame->Data[6] = *(Velocity_Tmp + 2);
		 CAN_TxFrame->Data[7] = *(Velocity_Tmp + 3);
		
	}else if(DM_Motor->Control_Mode == VELOCITY){
	
	  uint8_t *Velocity_Tmp;
		Velocity_Tmp = (uint8_t*) & Velocity;
		
    CAN_TxFrame->header.StdId = DM_Motor->CANFrame.TxStdId;
		CAN_TxFrame->Data[0] = *(Velocity_Tmp);
		CAN_TxFrame->Data[1] = *(Velocity_Tmp + 1);
		CAN_TxFrame->Data[2] = *(Velocity_Tmp + 2);
		CAN_TxFrame->Data[3] = *(Velocity_Tmp + 3);

	}
	 
	  USER_CAN_TxMessage(CAN_TxFrame);	

}
//------------------------------------------------------------------------------

/**
  * @brief  Update the DM_Motor Information
  * @param  StdId  pointer to the specifies the standard identifier.
  * @param  Rx_Buf  pointer to the can receive data
  * @param  DM_Motor pointer to a DM_Motor_Info_Typedef structure that contains the information of DM_Motor
  * @retval None
  */
void DM_Motor_Info_Update(uint32_t *StdId,uint8_t *Rx_Buf,DM_Motor_Info_Typedef *DM_Motor)
{
	/* Judge the StdId */
	 if(*StdId != DM_Motor->CANFrame.RxStdId) return;
	
	  DM_Motor->Data.State = Rx_Buf[0]>>4;
		DM_Motor->Data.P_int = ((uint16_t)(Rx_Buf[1]) <<8) | ((uint16_t)(Rx_Buf[2]));
		DM_Motor->Data.V_int = ((uint16_t)(Rx_Buf[3]) <<4) | ((uint16_t)(Rx_Buf[4])>>4);
		DM_Motor->Data.T_int = ((uint16_t)(Rx_Buf[4]&0xF) <<8) | ((uint16_t)(Rx_Buf[5]));
		DM_Motor->Data.Torque=  uint_to_float(DM_Motor->Data.T_int,-DM_Motor->Param_Range.T_MAX,DM_Motor->Param_Range.T_MAX,12);
		DM_Motor->Data.Position=uint_to_float(DM_Motor->Data.P_int,-DM_Motor->Param_Range.P_MAX,DM_Motor->Param_Range.P_MAX,16);
    DM_Motor->Data.Velocity=uint_to_float(DM_Motor->Data.V_int,-DM_Motor->Param_Range.V_MAX,DM_Motor->Param_Range.V_MAX,12);

    DM_Motor->Data.Temperature_MOS   = (float)(Rx_Buf[6]);
		DM_Motor->Data.Temperature_Rotor = (float)(Rx_Buf[7]);

}
//------------------------------------------------------------------------------	
	
static float uint_to_float(int X_int, float X_min, float X_max, int Bits){
	
    float span = X_max - X_min;
    float offset = X_min;
    return ((float)X_int)*span/((float)((1<<Bits)-1)) + offset;
}

static int float_to_uint(float x, float x_min, float x_max, int bits){
	
    float span = x_max - x_min;
    float offset = x_min;
    return (int) ((x-offset)*((float)((1<<bits)-1))/span);
}





