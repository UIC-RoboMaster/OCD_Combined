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


/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef DEVICE_MOTOR_H
#define DEVICE_MOTOR_H


/* Includes ------------------------------------------------------------------*/
#include "config.h"
#include "stm32f4xx.h"
#include "pid.h"

/* Exported types ------------------------------------------------------------*/


typedef enum
{
	_CAN1,
	_CAN2
}CANx_Type;

typedef enum
{
    S1,
    S2,
    S3,
    Toggle,
    MOTOR_NUM,
    
}SHOOT_Number_typedef;

typedef enum
{
    YAW,
	PITCH,
	MAGNIFIER,
    GIMBAL_NUM,
}GIMBAL_Number_typedef;


/**
 * @brief typedef enum that contains the Frame Identifier for DJI Motor Device.
 */
typedef enum
{
  DJI_TxFrame_HIGH = 0x1ffU,
  DJI_TxFrame_LOW = 0x200U,
  DJI_RxFrame_MIDDLE = 0x204U,
  DJI_MotorFrameId_NUM,
}DJI_MotorFrameId_e;

/**
 * @brief typedef enum that contains the Error status for Motor Device.
 */
typedef enum
{
  MOTOR_ERROR_NONE = 0x00U,   /*!< no error */
  MOTOR_CAN_OFFLINE = 0x01U,    /*!< CAN transfer failed */
  MOTOR_OVER_TEMPERATURE = 0x02U,   /*!< abnormal motor temperature */
}Motor_Status_e;

/**
 * @brief typedef enum that contains the type of RMD Motor Device.
 */
typedef enum{
	  RMD_L9025,
    RMD_MOTOR_TYPE_NUM,
}RMD_Motor_Type_e;


/*达妙*/
typedef enum{
    DM_J4310,
    DM_MOTOR_TYPE_NUM,
}DM_Motor_Type_e;



/**
 * @brief typedef enum that contains the type of DJI Motor Device.
 */
typedef enum{
    DJI_GM6020,
    DJI_M3508,
    DJI_M2006,
    DJI_MOTOR_TYPE_NUM,
}DJI_Motor_Type_e;

/**
 * @brief typedef structure that contains the information for the Motor Error handler.
 */
typedef struct 
{
  uint16_t ErrorCount;    /*!< Error status judgment count */
  Motor_Status_e Status;   /*!< Error status */
}Motor_ErrorrHandler_Typedef;

/**
 * @brief typedef structure that contains the information for the Motor CAN Transfer.
 */
typedef struct
{
  uint32_t TxStdId;   /*!< Specifies CAN transfer identifier */
  uint32_t RxStdId;   /*!< Specifies CAN transfer identifier */
  uint8_t FrameIndex;   /* index for motor transmit frame */
}Motor_CANFrameInfo_typedef;

/**
 * @brief typedef structure that contains the General information for the Motor Device.
 */
typedef struct 
{
  bool Initlized;   /*!< init flag */

  int16_t  current;   /*!< Motor electric current */
  int16_t  velocity;    /*!< Motor rotate velocity */
  int16_t  encoder;   /*!< Motor encoder angle */
  int16_t  last_encoder;   /*!< previous Motor encoder angle */
  float    angle;   /*!< Motor angle in degree */
  uint8_t  temperature;   /*!< Motor Temperature */
}Motor_GeneralInfo_Typedef;


/*达妙*/

typedef struct 
{
  bool Initlized;   /*!< init flag */

  uint32_t  id;
  uint32_t  error;
  float  angle;   
  float  velocity;    
  float  current;   /*!< Motor angle in degree */
  uint8_t  temperature;   /*!< Motor Temperature */
  uint8_t  mos_temperature;   /*!< Motor Temperature */

}DM_Motor_GeneralInfo_Typedef;


/**
 * @brief typedef structure that contains the information for the DJI Motor Device.
 */
typedef struct
{
			    uint32_t StdId;                    			/* 电机CAN_Id */
	DJI_Motor_Type_e Type;   /*!< Type of Motor */
  Motor_CANFrameInfo_typedef CANFrame;    /*!< information for the CAN Transfer */
	Motor_GeneralInfo_Typedef Data;   /*!< information for the Motor Device */
		 PID_Info_TypeDef Pid;            			/*载入PID信息，来自pid.c*/
     CAN_TypeDef *CANx;                			/*CAN口配置，CAN1/CAN2*/  

	Motor_ErrorrHandler_Typedef ERRORHandler;   /*!< information for the Motor Error */
}DJI_Motor_Info_Typedef;


/*达妙*/

typedef struct
{
	uint32_t StdId;                    			/* 电机CAN_Id */
	DM_Motor_Type_e Type;   /*!< Type of Motor */
    Motor_CANFrameInfo_typedef CANFrame;    /*!< information for the CAN Transfer */
	DM_Motor_GeneralInfo_Typedef Data;   /*!< information for the Motor Device */
    PID_Info_TypeDef Pid;            			/*载入PID信息，来自pid.c*/
    CAN_TypeDef *CANx;                			/*CAN口配置，CAN1/CAN2*/  
	Motor_ErrorrHandler_Typedef ERRORHandler;   /*!< information for the Motor Error */
}DM_Motor_Info_Typedef;


/**
 * @brief typedef structure that contains the information for the DJI Motor Device.
 */
typedef struct
{
	uint8_t order;   /*!< Motor feedback order */
	RMD_Motor_Type_e Type;   /*!< Type of Motor */
  Motor_CANFrameInfo_typedef CANFrame;    /*!< information for the CAN Transfer */
	Motor_GeneralInfo_Typedef Data;   /*!< information for the Motor Device */
	Motor_ErrorrHandler_Typedef ERRORHandler;   /*!< information for the Motor Error */
}RMD_L9025_Info_Typedef;

/* Exported functions prototypes ---------------------------------------------*/
/**
  * @brief  Update the DJI motor Information
  */
extern void DJI_Motor_Info_Update(uint32_t *StdId, uint8_t *rxBuf,DJI_Motor_Info_Typedef *DJI_Motor);

/*达妙*/
extern void DM_Motor_Info_Update(uint32_t *StdId, uint8_t *rxBuf,DM_Motor_Info_Typedef *DM_Motor);
extern void DM_Start(uint8_t *TX_Data);
extern void DM_Lock(uint8_t *TX_Data);
extern void DM_MIT_Torque_Ctrl(uint8_t *TX_Data,float Torque);
extern void DM_Reset(uint8_t *TX_Data);

/**
  * @brief  Update the RMD motor Information
	*/
extern void RMD_Motor_Info_Update(uint32_t *StdId, uint8_t *rxBuf,RMD_L9025_Info_Typedef *RMD_Motor);

extern DJI_Motor_Info_Typedef SHOOT_Motor[MOTOR_NUM];
extern DJI_Motor_Info_Typedef GIMBAL_YAW_Motor[GIMBAL_NUM];
extern DM_Motor_Info_Typedef GIMBAL_PITCH_Motor[GIMBAL_NUM];


#endif //DEVICE_MOTOR_H
