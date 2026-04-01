/**
 ******************************************************************************
 * @file           : Control_Task.c
 * @brief          : Control task
 * @author         : Yan Yuanbin
 * @date           : 2023/04/27
 * @version        : v1.0
 ******************************************************************************
 * @attention      : None
 ******************************************************************************
 */
/* USER CODE END Header */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef CONTROL_TASK_H
#define CONTROL_TASK_H

/* Includes ------------------------------------------------------------------*/
#include "stdint.h"
#include "stdbool.h"
#include "Power_Ctrl.h"

/**
 * @brief typedef structure that contains the information of chassis control
 */

typedef struct
{
  struct
  {
    float Vx;
    float Vy;
    float V1;
    float V2;
    float Chassis_Velocity[4]; 
  } Target;
  struct
  {
    float Vx;
    float Vy;
    float Vw;
  } Move;

  struct
  {
    float  Yaw_Angle;
    float Yaw_Velocity;
    float Chassis_Velocity[4];
  } Measure;
  float COS;
  float SIN;
  float Angle_gap;
  float Mid_angle;
  int16_t SendValue[4];
  uint8_t Gimbal_Mode;
  uint8_t Chassis_Mode;
  uint8_t S0;
  uint8_t S1;
  bool flag_lost;   
} Control_Info_Typedef;

typedef enum
{
  LF,
  LB,
  RB,
  RF
} MOtor_ID;
typedef enum
{
  GIMBAL_OFF,
  GIMBAL_IMU,
  GIMBAL_VISION,
  GIMBAL_MODE_NUM,
} Gimbal_Mode_e;
typedef enum
{
CHASSIS_Follow,
CHASSIS_IMU,
CHASSIS_OFF,

  CHASSIS_MODE_NUM,
} Chassis_Mode_e;
extern Control_Info_Typedef Control_Info;
extern PowerCtrl_Typedef PowerCtrl_Info;
#endif // CONTROL_TASK_H
