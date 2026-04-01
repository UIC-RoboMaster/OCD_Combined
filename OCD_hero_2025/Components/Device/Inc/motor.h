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
#include "bsp_can.h"

#define DM_P_MIN (-12.5f)
#define DM_P_MAX 12.5f
#define DM_V_MIN (-6.0f)
#define DM_V_MAX 6.0f
#define DM_T_MIN (-15.0f)
#define DM_T_MAX 15.0f
#define DMJ4310TransformAngle 14.4f

/* Exported types ------------------------------------------------------------*/

/**
 * @brief typedef enum that contains the Frame Identifier for DJI Motor Device.
 */
typedef enum
{
	DJI_TxFrame_HIGH = 0x1ffU,
	DJI_TxFrame_LOW = 0x200U,
	DJI_RxFrame_MIDDLE = 0x204U,
	DJI_MotorFrameId_NUM,
} DJI_MotorFrameId_e;

/**
 * @brief typedef enum that contains the Error status for Motor Device.
 */
typedef enum
{
	MOTOR_ERROR_NONE = 0x00U,		/*!< no error */
	MOTOR_CAN_OFFLINE = 0x01U,		/*!< CAN transfer failed */
	MOTOR_OVER_TEMPERATURE = 0x02U, /*!< abnormal motor temperature */
} Motor_Status_e;

/**
 * @brief typedef enum that contains the type of RMD Motor Device.
 */
typedef enum
{
	RMD_L9025,
	RMD_MOTOR_TYPE_NUM,
} RMD_Motor_Type_e;

/**
 * @brief typedef enum that contains the type of DJI Motor Device.
 */
typedef enum
{
	DJI_GM6020,
	DJI_M3508,
	DJI_M2006,
	DJI_MOTOR_TYPE_NUM,
} DJI_Motor_Type_e;

/**
 * @brief typedef structure that contains the information for the Motor Error handler.
 */
typedef struct
{
	uint16_t ErrorCount;   /*!< Error status judgment count */
	Motor_Status_e Status; /*!< Error status */
} Motor_ErrorrHandler_Typedef;

/**
 * @brief typedef structure that contains the information for the Motor CAN Transfer.
 */
typedef struct
{
	uint32_t TxStdId;	/*!< Specifies CAN transfer identifier */
	uint32_t RxStdId;	/*!< Specifies CAN transfer identifier */
	uint8_t FrameIndex; /* index for motor transmit frame */
} Motor_CANFrameInfo_typedef;

/**
 * @brief typedef structure that contains the General information for the Motor Device.
 */
typedef struct
{
	bool Initlized_anglesum; /*!< init flag */
	bool Initlized_angle;	 /*!< init flag */

	int16_t current;			   /*!< Motor electric current */
	int16_t velocity;			   /*!< Motor rotate velocity */
	int16_t encoder;			   /*!< Motor encoder angle */
	int16_t last_encoder_anglesum; /*!< previous Motor encoder angle */
	int16_t last_encoder_angle;
	float angle_sum;	 /*!< Motor anglesum in degree */
	float angle;		 /*!< Motor angle in degree */
	uint8_t temperature; /*!< Motor Temperature */
} Motor_GeneralInfo_Typedef;

/**
 * @brief typedef structure that contains the information for the DJI Motor Device.
 */
typedef struct
{
	DJI_Motor_Type_e Type;					  /*!< Type of Motor */
	Motor_CANFrameInfo_typedef CANFrame;	  /*!< information for the CAN Transfer */
	Motor_GeneralInfo_Typedef Data;			  /*!< information for the Motor Device */
	Motor_ErrorrHandler_Typedef ERRORHandler; /*!< information for the Motor Error */
											  // CAN_CheckTimeout_TypeDef CAN_CheckTimeout;
} DJI_Motor_Info_Typedef;

/**
 * @brief typedef structure that contains the information for the DJI Motor Device.
 */
typedef struct
{
	uint8_t order;							  /*!< Motor feedback order */
	RMD_Motor_Type_e Type;					  /*!< Type of Motor */
	Motor_CANFrameInfo_typedef CANFrame;	  /*!< information for the CAN Transfer */
	Motor_GeneralInfo_Typedef Data;			  /*!< information for the Motor Device */
	Motor_ErrorrHandler_Typedef ERRORHandler; /*!< information for the Motor Error */
} RMD_L9025_Info_Typedef;

/**************************************大疆**************************************/

typedef enum
{
	NONE = 0x00,
	Cascade = 0x01,
	InputFilter = 0x02,
} Motor_Improvement_e;

typedef struct
{
	bool Initlized;

	PID_Info_TypeDef *PID1;
	PID_Info_TypeDef *PID2;
	int16_t Output;
	int16_t Feedforward;
	uint8_t Improve;
} Motor_CtrlInfo_Typedef;

/**************************************大疆**************************************/

/**************************************达妙**************************************/

typedef enum
{
	DM_J4310,

} DM_Motor_Type_e;

typedef enum
{
	DM_START,
	DM_Enable,
	DM_Disable,
	DM_SetZeroPoint,
	DM_ClearError,

} DM_MotorMode_e;

typedef struct
{
	bool Initlized;

	struct
	{
		int angle;
		int velocity;
		int torque;
	} rx;
	uint8_t ID;
	uint8_t Error;
	float Angle;
	float Velocity;
	float Torque;
	uint8_t MOS_Temperature;
	uint8_t Rotor_Temperature;

} DM_Motor_GeneralInfo_Typedef;

typedef struct
{
	bool Enable_flag;

	DM_Motor_Type_e Type;
	Motor_CANFrameInfo_typedef CANFrame;
	DM_Motor_GeneralInfo_Typedef Data;
	Motor_CANFrameInfo_typedef ERRORHandler;
	CAN_TypeDef *CANx;
	uint8_t txBuf[8];

} DM_Motor_Info_Typedef;

typedef struct
{
	uint16_t Position_des;
	uint16_t Velocity_des;
	uint16_t Torque_des;
	uint16_t Kp_des;
	uint16_t Kd_des;

} DM_Motor_Send_Typedef;

/**************************************达妙**************************************/

/* Exported functions prototypes ---------------------------------------------*/
/**
 * @brief  Update the DJI motor Information
 */
extern void DJI_Motor_Info_Update(uint32_t *StdId, uint8_t *rxBuf, DJI_Motor_Info_Typedef *DJI_Motor);

/**
 * @brief  Update the RMD motor Information
 */
extern void RMD_Motor_Info_Update(uint32_t *StdId, uint8_t *rxBuf, RMD_L9025_Info_Typedef *RMD_Motor);

extern void DMMotorCANInit(DM_Motor_Info_Typedef *motorInfo, CAN_TypeDef *CANx, uint32_t TxStdId, uint32_t RxStdId, DM_Motor_Type_e type);
extern void DMMotorFeedback(uint32_t *StdId, uint8_t *rxBuf, DM_Motor_Info_Typedef *DM_Motor);
extern void DMMotorCtrl(DM_MotorMode_e motorMode, DM_Motor_Info_Typedef *motorInfo, float Position, float Velocity, float Kp, float Kd, float Torque);

extern void MotorCtrlInit(Motor_CtrlInfo_Typedef *CtrlInfo, float para1[PID_PARAMETER_NUM], float para2[PID_PARAMETER_NUM], Motor_Improvement_e Motor_Improve, PID_Improvement_e PID_Improve);
extern void MotorCtrl(bool MOTOR_STATE, Motor_CtrlInfo_Typedef *CtrlInfo, float Target, float Measure, float Measure_2, int16_t feedforward);
// extern void DJIMotorGrouping(MotorCtrl_Info_Typedef *group[4], MotorCtrl_Info_Typedef *Motor1, MotorCtrl_Info_Typedef *Motor2,
// 							 MotorCtrl_Info_Typedef *Motor3, MotorCtrl_Info_Typedef *Motor4);
// extern void DJIMotorGroupTx(MotorCtrl_Info_Typedef *group[4], uint8_t buffer[8], CAN_TypeDef *Instance, uint32_t StdId);
extern void DJIMotorCANRxInit(DJI_Motor_Info_Typedef *motorInfo, uint32_t RxStdId, DJI_Motor_Type_e type);

float uint_to_float(int x_int, float x_min, float x_max, int bits);

#endif // DEVICE_MOTOR_H
