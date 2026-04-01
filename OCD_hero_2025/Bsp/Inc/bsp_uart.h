/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : bsp_uart.c
  * @brief          : bsp uart functions 
  * @author         : Yan Yuanbin
  * @date           : 2023/04/27
  * @version        : v1.0
  ******************************************************************************
  * @attention      : none
  ******************************************************************************
  */
/* USER CODE END Header */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef BSP_UART_H
#define BSP_UART_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stdint.h"
#include <stdio.h>
#include <stdarg.h>
#include "string.h"


/* Enable anonymous union support */
#pragma anon_unions

typedef union
{
    struct
    {
        float txBuf_f[6];
        uint8_t tail[4];
    };
    uint8_t txBuf_u8[28];
} vofa_frame_typedef;

/* Exported functions prototypes ---------------------------------------------*/
/**
  * @brief  Configures the USART.
  */
extern void BSP_USART_Init(void);

extern void VofaSendMsg(vofa_frame_typedef *vofa_frame, float ch1, float ch2, float ch3, float ch4, float ch5, float ch6);
#endif //BSP_UART_H
