#ifndef BSP_CAN_H
#define BSP_CAN_H

#include "stm32h7xx.h"


extern void BSP_FDCAN_Init(void);

typedef struct {
		FDCAN_HandleTypeDef *hcan;
    FDCAN_TxHeaderTypeDef Header;
    uint8_t				Data[8];
}FDCAN_TxFrame_TypeDef;

typedef struct {
		FDCAN_HandleTypeDef *hcan;
    FDCAN_RxHeaderTypeDef Header;
    uint8_t 			Data[8];
} FDCAN_RxFrame_TypeDef;

typedef struct {
	int16_t Verifier[2];
  int16_t Judge;
}BoardCom_TypeDef;
extern BoardCom_TypeDef BoardCom;
extern FDCAN_TxFrame_TypeDef FDCAN1_TxFrame;
extern FDCAN_TxFrame_TypeDef FDCAN2_TxFrame;
extern FDCAN_TxFrame_TypeDef FDCAN3_TxFrame;
extern void User_FDCAN_AddMessageToTxFifoQ(FDCAN_TxFrame_TypeDef *FDCAN_TxFrame);

extern  uint8_t bit8tofloat[4];

#endif