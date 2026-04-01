#ifndef BSP_UART_H
#define BSP_UART_H

#include "stm32h7xx.h"


typedef struct{
float yaw_angle;
float Yaw_Gyro;
float distance;
uint8_t  fire;
uint8_t Yaw_int[4];
uint8_t Yaw_int_gyro[4];
uint8_t Minipc_int[4];
uint8_t remote_ch[10];
uint8_t navagation_x_init[4];
uint8_t navagation_y_init[4];
uint8_t navagation_z_init[4];
uint8_t distance_int[4];
float Minipc_yaw;
float last_yaw_minipc;	
	
	
}UART_485_Info_Typedef;




extern UART_485_Info_Typedef UART_485_COMMUNICATE;
extern void BSP_USART_Init(void);
extern void usart_printf(const char *fmt,...);		 
#endif