#ifndef Motor_H
#define Motor_H

#include "bsp_can.h"
#include "stdbool.h"

typedef enum
{
  FL,
  FB,
  RB,
  RL,
  NUM
} CHASSISMOTOR_ENUM;
typedef enum
{
  GIMBAL_MOTOR_YAW,
  GIAMBL_MOTOR_F,
  GIMBAL_MOTOR_NUM,
} GIMBALMOTOR_ENUM;

typedef enum
{
  DM_4310,
  DM_6220,
  DM_8009,
  DM_Motor_Type_Num,
} DM_Motor_Type_e;

typedef enum
{
  DJI_GM6020,
  DJI_M3508,
  DJI_M2006,
  DJI_AGV3508,
  DJI_MOTOR_TYPE_NUM,
} DJI_Motor_Type_e;

typedef enum
{

  Motor_Enable,
  Motor_Disable,
  Motor_Save_Zero_Position,
  MIT_Motor_CMD_Type_Num,

} MIT_Motor_CMD_e;

typedef enum
{
  DJI_TxFrame_HIGH = 0x1ffU,
  DJI_TxFrame_LOW = 0x200U,
  DJI_RxFrame_MIDDLE = 0x204U,
  DJI_MotorFrameId_NUM,
} DJI_MotorFrameId_e;

typedef enum
{
  MOTOR_ERROR_NONE = 0x00U,       /*!< no error */
  MOTOR_CAN_OFFLINE = 0x01U,      /*!< CAN transfer failed */
  MOTOR_OVER_TEMPERATURE = 0x02U, /*!< abnormal motor temperature */
} Motor_Status_e;

typedef struct
{
  uint8_t State; /*!< Motor ERROR Message */
  uint16_t P_int;
  uint16_t V_int;
  uint16_t T_int;
  float Position;          /*!< Motor Positon */
  float Velocity;          /*!< Motor Velocity  */
  float Torque;            /*!< Motor Torque */
  float Temperature_MOS;   /*!< Motor Temperature_MOS */
  float Temperature_Rotor; /*!< Motor Temperature_Rotor */
} DM_Motor_Data_Typedef;

typedef struct
{
  uint8_t ID;
  uint8_t State;
  uint16_t P_int;
  uint16_t V_int;
  uint16_t C_int;
  uint16_t T_int;
  float Position; /*!< Motor Positon */
  float Velocity; /*!< Motor Velocity  */
  float Current;
  float Torque; /*!< Motor Torque */

} GIM_Motor_Data_Typedef;

typedef struct
{
  uint32_t Tx_Identifier;
  uint32_t Rx_Identifier;
} Motor_CANIdentifierInfo_typedef;

typedef struct
{
  bool lost;
  uint8_t Oline_cnt;
  Motor_CANIdentifierInfo_typedef CAN_Identifier_Info;
  DM_Motor_Type_e Type;
  DM_Motor_Data_Typedef Data;
} DM_Motor_Info_Typedef;

typedef struct
{
  bool lost;
  uint8_t Oline_cnt;
  Motor_CANIdentifierInfo_typedef CAN_Identifier_Info;
  GIM_Motor_Data_Typedef Data;
} GIM_Motor_Info_Typedef;

typedef struct
{
  float KP;
  float KD;
  float Position; /*!< Motor Positon */
  float Velocity; /*!< Motor Velocity  */
  float Torque;   /*!< Motor Torque */

} MIT_Motor_Control_Typedef;

typedef struct
{
  bool Initlized; /*!< init flag */

  int16_t Current;      /*!< Motor electric current */
  int16_t Velocity;     /*!< Motor rotate velocity */
  int16_t Encoder;      /*!< Motor encoder angle */
  int16_t Last_Encoder; /*!< previous Motor encoder angle */
  float Angle;          /*!< Motor angle in degree */
  uint8_t Temperature;  /*!< Motor Temperature */
} Motor_GeneralInfo_Typedef;

typedef struct
{
  uint32_t TxStdId;   /*!< Specifies CAN transfer identifier */
  uint32_t RxStdId;   /*!< Specifies CAN transfer identifier */
  uint8_t FrameIndex; /* index for motor transmit frame */
} Motor_CANFrameInfo_typedef;

typedef struct
{
  DJI_Motor_Type_e Type;               /*!< Type of Motor */
  Motor_CANFrameInfo_typedef CANFrame; /*!< information for the CAN Transfer */
  Motor_GeneralInfo_Typedef Data;      /*!< information for the Motor Device */
} DJI_Motor_Info_Typedef;

void DM_Motor_Info_Update(uint32_t *Identifier, uint8_t *Data, DM_Motor_Info_Typedef *DM_Motor);
void MIT_Motor_Command(FDCAN_TxFrame_TypeDef *TxFrame, uint16_t TxStdId, uint8_t CMD);

extern void GIM_Motor_Info_Update(uint32_t *Identifier, uint8_t *Data, GIM_Motor_Info_Typedef *GIM_Motor);

extern void DM_Motor_CAN_TxMessage(FDCAN_TxFrame_TypeDef *TxFrame, DM_Motor_Info_Typedef *DM_Motor,
                                   float Postion, float Velocity, float KP, float KD, float Torque);
extern void GIM_Motor_Motor_CAN_TxMessage(FDCAN_TxFrame_TypeDef *TxFrame, GIM_Motor_Info_Typedef *GIM_Motor,
                                          float Postion, float Velocity, float KP, float KD, float Torque);
extern void DJI_Motor_Info_Update(uint32_t *StdId, uint8_t *rxBuf, DJI_Motor_Info_Typedef *DJI_Motor);
extern DJI_Motor_Info_Typedef Motor_Travel[NUM];
extern DJI_Motor_Info_Typedef Motor_Gimbal[GIMBAL_MOTOR_NUM];
extern DJI_Motor_Info_Typedef Motor_Course[NUM];
#endif