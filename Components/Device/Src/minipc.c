/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file           : minipc.c
 * @brief          : minipc interfaces functions
 * @author         : Yan Yuanbin
 * @date           : 2023/04/27
 * @version        : v1.0
 ******************************************************************************
 * @attention      : to be tested
 ******************************************************************************
 */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "minipc.h"
#include "usbd_cdc_if.h"
#include "crc.h"
#include "INS_Task.h"

/* Private variables ---------------------------------------------------------*/
/**
 * @brief Buffer of MiniPC data to be sent
 */
uint8_t MiniPC_SendBuf[MINIPC_SENDLENGTH];

/**
 * @brief structure that contains the information for the MiniPC Receive Data.
 */
MiniPC_ReceivePacket_Typedef MiniPC_ReceivePacket = {
    .header = 0xff,
    .ender = 0x0d,
};
/**
 * @brief structure that contains the information for the MiniPC Transmit Data.
 */
MiniPC_SendPacket_Typedef MiniPC_SendPacket = {
    .header = 0xff,
    .ender = 0x0d,
    .reserved = 0,
    .mode = 0,
};

// uint8_t *minipc_yaw;
// uint8_t *minipc_roll;
// uint8_t *minipc_pitch;

MiniPC_SendPacket_Typedef MiniPC_SendPacket;

/**
 * @brief  Send the MiniPC frame Information according the USB CDC
 * @param  SendPacket: pointer to MiniPC_SendPacket_Typedef structure that
 *         contains the information for the MiniPC Transmit Data.
 * @retval none
 */
void MiniPC_SendFrameInfo(MiniPC_SendPacket_Typedef *SendPacket)
{
    /* calculate the crc16 */
    // SendPacket->checksum = get_CRC16_check_sum((uint8_t *)SendPacket,MINIPC_SENDLENGTH-2,0xffff);

    /* store the MiniPC data to be sent */
    memcpy(MiniPC_SendBuf, (uint8_t *)SendPacket, MINIPC_SENDLENGTH);

    // minipc_yaw = (uint8_t *)&INS_Info.Yaw_Angle;
    // minipc_roll = (uint8_t *)&INS_Info.Roll_Angle;
    // minipc_pitch = (uint8_t *)&INS_Info.Pitch_Angle;

    // MiniPC_SendBuf[0] = 0xff;
    // MiniPC_SendBuf[1] = 0;
    // MiniPC_SendBuf[2] = *minipc_pitch;
    // MiniPC_SendBuf[3] = *(minipc_pitch + 1);
    // MiniPC_SendBuf[4] = *(minipc_pitch + 2);
    // MiniPC_SendBuf[5] = *(minipc_pitch + 3);
    // MiniPC_SendBuf[6] = *minipc_roll;
    // MiniPC_SendBuf[7] = *(minipc_roll + 1);
    // MiniPC_SendBuf[8] = *(minipc_roll + 2);
    // MiniPC_SendBuf[9] = *(minipc_roll + 3);
    // MiniPC_SendBuf[10] = *minipc_yaw;
    // MiniPC_SendBuf[11] = *(minipc_yaw + 1);
    // MiniPC_SendBuf[12] = *(minipc_yaw + 2);
    // MiniPC_SendBuf[13] = *(minipc_yaw + 3);
    // MiniPC_SendBuf[14] = 0x00;
    // MiniPC_SendBuf[15] = 0x0d;

    /* USB Send data */
    CDC_Transmit_FS(MiniPC_SendBuf, MINIPC_SENDLENGTH);
}
//------------------------------------------------------------------------------

/**
 * @brief  Receive the MiniPC frame Information according the USB CDC
 * @param  Buf: Buffer of data to be received
 * @param  Len: Number of data received (in bytes)
 * @retval none
 */
void MiniPC_RecvFrameInfo(uint8_t *Buf, const uint32_t *Len)
{
    /* Judge the crc16 */
    // if(verify_CRC16_check_sum(Buf,*Len) != true)
    // {
    //   return ;
    // }

    /* judge the frame header */
    if (Buf[0] == MiniPC_ReceivePacket.header)
    {
        /* store the receive data */
        memcpy(&MiniPC_ReceivePacket, Buf, *Len);
    }
}
//------------------------------------------------------------------------------
