/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file           : bsp_can.c
 * @brief          : bsp can functions
 * @author         : Yan Yuanbin
 * @date           : 2023/04/27
 * @version        : v1.0
 ******************************************************************************
 * @attention      : Pay attention to enable the can filter
 ******************************************************************************
 */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "bsp_can.h"
#include "can.h"
#include "motor.h"
#include "COMM_Task.h"
#include "Motion_Task.h"

/* Private variables ---------------------------------------------------------*/

CAN_RxFrameTypeDef CAN1_RxInstance;
CAN_RxFrameTypeDef CAN2_RxInstance;

/**
 * @brief the structure that contains the Information of CAN Receive.
 */
// static CAN_RxHeaderTypeDef USER_CAN_RxInstance;
/**
 * @brief the array that contains the Information of CAN Receive data.
 */
// static uint8_t USER_CAN_RxFrameData[8];

/**
 * @brief the structure that contains the Information of CAN Transmit.
 */
static CAN_TxHeaderTypeDef CAN1_FrameTxInstance = {
    .DLC = 0x08,
    .IDE = CAN_ID_STD,
    .RTR = CAN_RTR_DATA,
};

/**
 * @brief the structure that contains the Information of CAN Transmit.
 */
static CAN_TxHeaderTypeDef CAN2_FrameTxInstance = {
    .DLC = 0x08,
    .IDE = CAN_ID_STD,
    .RTR = CAN_RTR_DATA,
};

/**
 * @brief  Configures the CAN Filter.
 * @param  None
 * @retval None
 */
void BSP_CAN_Init(void)
{
    CAN_FilterTypeDef CAN1_FilterConfig = {0};
    /* Update the CAN1 filter Conifguration */
    CAN1_FilterConfig.FilterActivation = ENABLE;
    CAN1_FilterConfig.FilterMode = CAN_FILTERMODE_IDMASK;
    CAN1_FilterConfig.FilterScale = CAN_FILTERSCALE_32BIT;
    CAN1_FilterConfig.FilterIdHigh = 0x0000;
    CAN1_FilterConfig.FilterIdLow = 0x0000;
    CAN1_FilterConfig.FilterMaskIdHigh = 0x0000;
    CAN1_FilterConfig.FilterMaskIdLow = 0x0000;
    CAN1_FilterConfig.FilterBank = 0;
    CAN1_FilterConfig.FilterFIFOAssignment = CAN_RX_FIFO0;
    CAN1_FilterConfig.SlaveStartFilterBank = 0;
    /* configures the CAN1 filter */
    if (HAL_CAN_ConfigFilter(&hcan1, &CAN1_FilterConfig) != HAL_OK)
    {
        Error_Handler();
    }
    /* Start the CAN1 module. */
    HAL_CAN_Start(&hcan1);
    /* Enable CAN1 FIFO0 interrupts */
    HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING);
    /* Update the CAN2 filter Conifguration */
    CAN_FilterTypeDef CAN2_FilterConfig = {0};
    CAN2_FilterConfig.FilterActivation = ENABLE;
    CAN2_FilterConfig.FilterMode = CAN_FILTERMODE_IDMASK;
    CAN2_FilterConfig.FilterScale = CAN_FILTERSCALE_32BIT;
    CAN2_FilterConfig.FilterIdHigh = 0x0000;
    CAN2_FilterConfig.FilterIdLow = 0x0000;
    CAN2_FilterConfig.FilterMaskIdHigh = 0x0000;
    CAN2_FilterConfig.FilterMaskIdLow = 0x0000;
    CAN2_FilterConfig.FilterBank = 14;
    CAN2_FilterConfig.FilterFIFOAssignment = CAN_RX_FIFO1;
    CAN2_FilterConfig.SlaveStartFilterBank = 14;
    /* configures the CAN2 filter */
    if (HAL_CAN_ConfigFilter(&hcan2, &CAN2_FilterConfig) != HAL_OK)
    {
        Error_Handler();
    }
    /* Start the CAN2 module. */
    HAL_CAN_Start(&hcan2);
    /* Enable CAN2 FIFO1 interrupts */
    HAL_CAN_ActivateNotification(&hcan2, CAN_IT_RX_FIFO1_MSG_PENDING);
}

//------------------------------------------------------------------------------

/**
 * @brief  USER function to transmit the Specifies message.
 * @param  Instance: pointer to the CAN Register base address
 * @param  data: pointer to the CAN transmit data
 * @retval None
 */
void USER_CAN_TxMessage(CAN_TypeDef *Instance, uint32_t StdId, uint8_t data[8], uint8_t length)
{
    static uint32_t TxMailbox = 0;

    /* Add a message to the first free Tx mailbox and activate the corresponding transmission request. */
    if (Instance == CAN1)
    {
        CAN1_FrameTxInstance.StdId = StdId;
        CAN1_FrameTxInstance.DLC = length;
        HAL_CAN_AddTxMessage(&hcan1, &CAN1_FrameTxInstance, data, &TxMailbox);
    }
    else if (Instance == CAN2)
    {
        CAN2_FrameTxInstance.StdId = StdId;
        CAN2_FrameTxInstance.DLC = length;
        HAL_CAN_AddTxMessage(&hcan2, &CAN2_FrameTxInstance, data, &TxMailbox);
    }
}
//------------------------------------------------------------------------------

/**
 * @brief  USER function to converting the CAN1 received message.
 * @param  Instance: pointer to the CAN Register base address
 * @param  StdId: Specifies the standard identifier.
 * @param  data: array that contains the received massage.
 * @retval None
 */
static void CAN1_RxFifo0RxHandler(uint32_t *StdId, uint8_t data[8])
{
    DJI_Motor_Info_Update(StdId, data, &comm.from_gimbal.yaw);
    DJI_Motor_Info_Update(StdId, data, &comm.from_gimbal.trigger);

    if (*StdId == comm.from_gimbal.StdId)
    {
        //        if (comm.from_gimbal.check_comm_timeout.pre_toggle_bit == comm.from_gimbal.check_comm_timeout.toggle_bit)
        //        {
        //            if (comm.from_gimbal.check_comm_timeout.cnt == 0)
        //            {
        //                comm.from_gimbal.check_comm_timeout.cnt = (HAL_GetTick() * 1e-3);
        //            }
        //            else if (((HAL_GetTick() * 1e-3) - comm.from_gimbal.check_comm_timeout.cnt) > 1.5)
        //            {
        //                chassis.mode = Disable_chassis;
        //                chassis.coord.pre1_Vx = 0;
        //                chassis.coord.pre1_Vy = 0;
        //                comm.from_gimbal.check_comm_timeout.is_timeout = true;
        //            }
        //        }
        //        else
        //        {
        //            comm.from_gimbal.check_comm_timeout.is_timeout = false;
        //            if ((((HAL_GetTick() * 1e-3) - comm.from_gimbal.check_comm_timeout.cnt) > 1.5) && (comm.from_gimbal.check_comm_timeout.is_timeout == false))
        //            {
        //                comm.from_gimbal.check_comm_timeout.cnt = 0;
        //            }
        //        }

        comm.from_gimbal.rxbuf[0] = ((int16_t)data[0] << 8 | (int16_t)data[1]);
        comm.from_gimbal.rxbuf[1] = ((int16_t)data[2] << 8 | (int16_t)data[3]);
        comm.from_gimbal.rxbuf[2] = ((int16_t)data[4] << 8 | (int16_t)data[5]);
        comm.from_gimbal.rxbuf[3] = ((int16_t)data[6] << 8 | (int16_t)data[7]);

        comm.from_gimbal.check_comm_timeout.cnt++;
        comm.from_gimbal.check_comm_timeout.last_time = HAL_GetTick();
    }
}
//------------------------------------------------------------------------------

/**
 * @brief  USER function to converting the CAN2 received message.
 * @param  Instance: pointer to the CAN Register base address
 * @param  StdId: Specifies the standard identifier.
 * @param  data: array that contains the received massage.
 * @retval None
 */
static void CAN2_RxFifo1RxHandler(uint32_t *StdId, uint8_t data[8])
{
    DJI_Motor_Info_Update(StdId, data, &chassis.motor.LF);
    DJI_Motor_Info_Update(StdId, data, &chassis.motor.LB);
    DJI_Motor_Info_Update(StdId, data, &chassis.motor.RB);
    DJI_Motor_Info_Update(StdId, data, &chassis.motor.RF);
    // DJI_Motor_Info_Update(StdId, data, &chassis.motor.thrust_L);
    // DJI_Motor_Info_Update(StdId, data, &chassis.motor.thrust_R);

    if (*StdId == 0x220)
    {
        super_cap.chassis_power_measure = ((int16_t)data[0] << 8 | (int16_t)data[1]) / 100.f;
        super_cap.cap_percent = data[3];
        super_cap.total_power = ((int16_t)data[4] << 8 | (int16_t)data[5]) / 100.f;

        super_cap.is_update = true;
    }
}
//------------------------------------------------------------------------------

/**
 * @brief  Rx FIFO 0 message pending callback.
 * @param  hcan pointer to a CAN_HandleTypeDef structure that contains
 *         the configuration information for the specified CAN.
 * @retval None
 */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    /* Get an CAN frame from the Rx FIFO zone into the message RAM. */
    HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &CAN1_RxInstance.header, CAN1_RxInstance.Data);
    /* judge the instance of receive frame data */
    CAN1_RxFifo0RxHandler(&CAN1_RxInstance.header.StdId, CAN1_RxInstance.Data);
}
//------------------------------------------------------------------------------
void HAL_CAN_RxFifo1MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    /* Get an CAN frame from the Rx FIFO one into the message RAM. */
    HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO1, &CAN2_RxInstance.header, CAN2_RxInstance.Data);
    /* judge the instance of receive frame data */
    CAN2_RxFifo1RxHandler(&CAN2_RxInstance.header.StdId, CAN2_RxInstance.Data);
}
//------------------------------------------------------------------------------
void MonitorValueIncrease(uint32_t last_time, uint32_t last_value, void *execute(void))
{
    uint32_t current_time;
    uint32_t current_value;
    current_time = HAL_GetTick();
    current_value = last_value;

    if ((current_value == last_value) && ((current_time - last_time) > 1000))
    {
        execute();
    }
}
