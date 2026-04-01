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

/* Includes ------------------------------------------------------------------*/
#include "motor.h"
#include "pid.h"
#include "remote_control.h"
#include "bsp_can.h"

/* Private function prototypes -----------------------------------------------*/
/**
 * @brief  transform the encoder(0-8192) to anglesum(3.4E38)
 */
static float encoder_to_anglesum(Motor_GeneralInfo_Typedef *, float, uint16_t);
/**
 * @brief  transform the encoder(0-8192) to angle(-180-180)
 */
float encoder_to_angle(Motor_GeneralInfo_Typedef *, float, uint16_t);
/**
 * @brief  Judge the DJI Motor state
 */
static void DJI_Motor_ErrorHandler(DJI_Motor_Info_Typedef *);

/**
 * @brief  Update the DJI motor Information
 * @param  StdId  pointer to the specifies the standard identifier.
 * @param  rxBuf  pointer to the can receive data
 * @param  DJI_Motor pointer to a DJI_Motor_Info_t structure
 *         that contains the information of DJI motor
 * @retval None
 */
void DJI_Motor_Info_Update(uint32_t *StdId, uint8_t *rxBuf, DJI_Motor_Info_Typedef *DJI_Motor)
{
    /* check the StdId */
    if (*StdId != DJI_Motor->CANFrame.RxStdId)
        return;

    /* check the can timeout */
    // CAN_CheckTimeout(&DJI_Motor->CAN_CheckTimeout);

    /* transforms the  general motor data */
    DJI_Motor->Data.temperature = rxBuf[6];
    DJI_Motor->Data.encoder = ((int16_t)rxBuf[0] << 8 | (int16_t)rxBuf[1]);
    DJI_Motor->Data.velocity = ((int16_t)rxBuf[2] << 8 | (int16_t)rxBuf[3]);
    DJI_Motor->Data.current = ((int16_t)rxBuf[4] << 8 | (int16_t)rxBuf[5]);

    /* Judge the motor error	*/
    DJI_Motor_ErrorHandler(DJI_Motor);

    /* update the txframe id and index */
    if ((DJI_Motor->Data.Initlized_angle != true) && (DJI_Motor->Data.angle_sum != true))
    {
        if (DJI_Motor->CANFrame.RxStdId > DJI_RxFrame_MIDDLE)
        {
            DJI_Motor->CANFrame.TxStdId = DJI_TxFrame_HIGH;
            DJI_Motor->CANFrame.FrameIndex = 2 * (DJI_Motor->CANFrame.RxStdId - DJI_RxFrame_MIDDLE - 0x01U);
        }
        else if (DJI_Motor->CANFrame.RxStdId > DJI_TxFrame_LOW)
        {
            DJI_Motor->CANFrame.TxStdId = DJI_TxFrame_LOW;
            DJI_Motor->CANFrame.FrameIndex = 2 * (DJI_Motor->CANFrame.RxStdId - DJI_TxFrame_LOW - 0x01U);
        }
    }

    /* transform the encoder to anglesum */
    switch (DJI_Motor->Type)
    {
    case DJI_GM6020:
        DJI_Motor->Data.angle_sum = encoder_to_anglesum(&DJI_Motor->Data, 1.f, 8192);
        DJI_Motor->Data.angle = encoder_to_angle(&DJI_Motor->Data, 1.f, 8192);
        break;

    case DJI_M3508:
        DJI_Motor->Data.angle_sum = encoder_to_anglesum(&DJI_Motor->Data, 3591.f / 187.f, 8192);
        DJI_Motor->Data.angle = encoder_to_angle(&DJI_Motor->Data, 3591.f / 187.f, 8192);
        break;

    case DJI_M2006:
        DJI_Motor->Data.angle_sum = encoder_to_anglesum(&DJI_Motor->Data, 36.f, 8192);
        DJI_Motor->Data.angle = encoder_to_angle(&DJI_Motor->Data, 36.f, 8192);
        break;

    default:
        break;
    }
}
//------------------------------------------------------------------------------

/**
 * @brief  Update the RMD motor Information
 * @param  StdId  pointer to the specifies the standard identifier.
 * @param  rxBuf  pointer to the can receive data
 * @param  RMD_Motor pointer to a RMD_L9025_Info_Typedef structure that contains the information of RMD motor
 * @retval None
 */
void RMD_Motor_Info_Update(uint32_t *StdId, uint8_t *rxBuf, RMD_L9025_Info_Typedef *RMD_Motor)
{
    /* Judge the StdId */
    if (*StdId != RMD_Motor->CANFrame.RxStdId)
    {
        return;
    }

    /* Update the receive order */
    RMD_Motor->order = rxBuf[0];

    /* transforms the  general motor data */
    RMD_Motor->Data.temperature = rxBuf[1];
    RMD_Motor->Data.current = ((int16_t)(rxBuf[2]) | (int16_t)(rxBuf[3] << 8));
    RMD_Motor->Data.velocity = ((int16_t)(rxBuf[4]) | (int16_t)(rxBuf[5] << 8));
    RMD_Motor->Data.encoder = ((int16_t)(rxBuf[6]) | (int16_t)(rxBuf[7] << 8));

    /* transform the encoder to anglesum */
    switch (RMD_Motor->Type)
    {
    case RMD_L9025:
        RMD_Motor->Data.angle = encoder_to_anglesum(&RMD_Motor->Data, 1.f, 32768);
        break;

    default:
        break;
    }
}
//------------------------------------------------------------------------------

/**
 * @brief  transform the encoder(0-8192) to anglesum(3.4E38)
 * @param  *Info        pointer to a Motor_GeneralInfo_Typedef structure that
 *					             contains the infomation for the specified motor
 * @param  torque_ratio the specified motor torque ratio
 * @param  MAXencoder   the specified motor max encoder number
 * @retval anglesum
 */
static float encoder_to_anglesum(Motor_GeneralInfo_Typedef *Info, float torque_ratio, uint16_t MAXencoder)
{
    float res1 = 0, res2 = 0;

    if (Info == NULL)
        return 0;

    /* Judge the motor Initlized */
    if (Info->Initlized_anglesum != true)
    {
        /* update the last encoder */
        Info->last_encoder_anglesum = Info->encoder;

        /* reset the angle */
        Info->angle_sum = 0;

        /* Set the init flag */
        Info->Initlized_anglesum = true;
    }

    /* get the possiable min encoder err */
    if (Info->encoder < Info->last_encoder_anglesum)
    {
        res1 = Info->encoder - Info->last_encoder_anglesum + MAXencoder;
    }
    else if (Info->encoder > Info->last_encoder_anglesum)
    {
        res1 = Info->encoder - Info->last_encoder_anglesum - MAXencoder;
    }
    res2 = Info->encoder - Info->last_encoder_anglesum;

    /* update the last encoder */
    Info->last_encoder_anglesum = Info->encoder;

    /* transforms the encoder data to tolangle */
    if (fabsf(res1) > fabsf(res2))
    {
        Info->angle_sum += (float)res2 / (MAXencoder * torque_ratio) * 360.f;
    }
    else
    {
        Info->angle_sum += (float)res1 / (MAXencoder * torque_ratio) * 360.f;
    }

    return Info->angle_sum;
}
//------------------------------------------------------------------------------

/**
 * @brief  float loop constrain
 * @param  Input    the specified variables
 * @param  minValue minimum number of the specified variables
 * @param  maxValue maximum number of the specified variables
 * @retval variables
 */
static float f_loop_constrain(float Input, float minValue, float maxValue)
{
    if (maxValue < minValue)
    {
        return Input;
    }

    float len = maxValue - minValue;

    if (Input > maxValue)
    {
        do
        {
            Input -= len;
        } while (Input > maxValue);
    }
    else if (Input < minValue)
    {
        do
        {
            Input += len;
        } while (Input < minValue);
    }
    return Input;
}
//------------------------------------------------------------------------------

/**
 * @brief  transform the encoder(0-8192) to angle(-180-180)
 * @param  *Info        pointer to a Motor_GeneralInfo_Typedef structure that
 *					             contains the infomation for the specified motor
 * @param  torque_ratio the specified motor torque ratio
 * @param  MAXencoder   the specified motor max encoder number
 * @retval angle
 */
// float encoder_to_angle(Motor_GeneralInfo_Typedef *Info, float torque_ratio, uint16_t MAXencoder)
// {
// 	float encoder_err = 0.f;

// 	/* check the motor init */
// 	if (Info->Initlized != true)
// 	{
// 		/* update the last encoder */
// 		Info->last_encoder = Info->encoder;

// 		/* reset the angle */
// 		Info->angle = 0;

// 		/* config the init flag */
// 		Info->Initlized = true;
// 	}

// 	encoder_err = Info->encoder - Info->last_encoder;

// 	/* 0 -> MAXencoder */
// 	if (encoder_err > MAXencoder * 0.5f)
// 	{
// 		Info->angle += (float)(encoder_err - MAXencoder) / (MAXencoder * torque_ratio) * 360.f;
// 	}
// 	/* MAXencoder-> 0 */
// 	else if (encoder_err < -MAXencoder * 0.5f)
// 	{
// 		Info->angle += (float)(encoder_err + MAXencoder) / (MAXencoder * torque_ratio) * 360.f;
// 	}
// 	else
// 	{
// 		Info->angle += (float)(encoder_err) / (MAXencoder * torque_ratio) * 360.f;
// 	}

// 	/* update the last encoder */
// 	Info->last_encoder = Info->encoder;

// 	/* loop constrain */
// 	f_loop_constrain(Info->angle, -180.f, 180.f);

// 	return Info->angle;
// }

float encoder_to_angle(Motor_GeneralInfo_Typedef *Info, float torque_ratio, uint16_t MAXencoder)
{
    float encoder_err = 0.f;

    /* check the motor init */
    if (Info->Initlized_angle != true)
    {
        /* update the last encoder */
        Info->last_encoder_angle = Info->encoder;

        /* reset the angle */
        Info->angle = Info->encoder / (MAXencoder * torque_ratio) * 360.f;

        /* config the init flag */
        Info->Initlized_angle = true;
    }

    encoder_err = Info->encoder - Info->last_encoder_angle;

    /* 0 -> MAXencoder */
    if (encoder_err > MAXencoder * 0.5f)
    {
        Info->angle += (float)(encoder_err - MAXencoder) / (MAXencoder * torque_ratio) * 360.f;
    }
    /* MAXencoder-> 0 */
    else if (encoder_err < -MAXencoder * 0.5f)
    {
        Info->angle += (float)(encoder_err + MAXencoder) / (MAXencoder * torque_ratio) * 360.f;
    }
    else
    {
        Info->angle += (float)(encoder_err) / (MAXencoder * torque_ratio) * 360.f;
    }

    /* update the last encoder */
    Info->last_encoder_angle = Info->encoder;

    /* loop constrain */
    Info->angle = f_loop_constrain(Info->angle, -180.f, 180.f);

    return Info->angle;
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
    if (DJI_Motor->Data.temperature > 80)
    {
        DJI_Motor->ERRORHandler.ErrorCount++;

        if (DJI_Motor->ERRORHandler.ErrorCount > 200)
        {
            DJI_Motor->ERRORHandler.Status = MOTOR_OVER_TEMPERATURE;
            DJI_Motor->ERRORHandler.ErrorCount = 0;
        }
    }
    else
    {
        DJI_Motor->ERRORHandler.ErrorCount = 0;
        DJI_Motor->ERRORHandler.Status = MOTOR_ERROR_NONE;
    }

    // if (DJI_Motor->CAN_CheckTimeout.is_timeout == true)
    //     DJI_Motor->ERRORHandler.Status = MOTOR_CAN_OFFLINE;
    // else
    //     DJI_Motor->ERRORHandler.Status = MOTOR_ERROR_NONE;
}
//------------------------------------------------------------------------------

/**************************************大疆**************************************/

void MotorCtrlInit(Motor_CtrlInfo_Typedef *CtrlInfo, float para1[PID_PARAMETER_NUM], float para2[PID_PARAMETER_NUM], Motor_Improvement_e Motor_Improve, PID_Improvement_e PID_Improve)
{
    if (CtrlInfo->Initlized != true)
    {
        if (Motor_Improve == NONE)
        {
            CtrlInfo->Improve = NONE;
            CtrlInfo->PID2 = NULL;

            CtrlInfo->PID1 = (PID_Info_TypeDef *)malloc(sizeof(PID_Info_TypeDef));
            if (CtrlInfo->PID1 == NULL)
                return; // 检查内存分配是否成功
            memset(CtrlInfo->PID1, 0, sizeof(PID_Info_TypeDef));
            PID_Init(CtrlInfo->PID1, PID_POSITION, para1, PID_Improve);

            CtrlInfo->Initlized = true;
        }

        else if (Motor_Improve == Cascade)
        {
            CtrlInfo->Improve = Cascade;

            CtrlInfo->PID1 = (PID_Info_TypeDef *)malloc(sizeof(PID_Info_TypeDef));
            if (CtrlInfo->PID1 == NULL)
                return; // 检查内存分配是否成功
            memset(CtrlInfo->PID1, 0, sizeof(PID_Info_TypeDef));
            PID_Init(CtrlInfo->PID1, PID_POSITION, para1, PID_Improve);

            CtrlInfo->PID2 = (PID_Info_TypeDef *)malloc(sizeof(PID_Info_TypeDef));
            if (CtrlInfo->PID2 == NULL)
                return; // 检查内存分配是否成功
            memset(CtrlInfo->PID2, 0, sizeof(PID_Info_TypeDef));
            PID_Init(CtrlInfo->PID2, PID_POSITION, para2, PID_Improve);

            CtrlInfo->Initlized = true;
        }
    }
}

void MotorCtrl(bool MOTOR_STATE, Motor_CtrlInfo_Typedef *CtrlInfo, float Target, float Measure, float Measure_2, int16_t feedforward)
{
    if (CtrlInfo->Initlized != true)
        return;

    if (MOTOR_STATE != true)
    {
        CtrlInfo->Output = 0;
    }

    else if (MOTOR_STATE == true)
    {
        CtrlInfo->Feedforward = feedforward;

        if (CtrlInfo->Improve == NONE)
        {
            CtrlInfo->Output = f_PID_Calculate(CtrlInfo->PID1, Target, Measure) + CtrlInfo->Feedforward;
        }
        else if (CtrlInfo->Improve == Cascade)
        {
            f_PID_Calculate(CtrlInfo->PID1, Target, Measure);
            CtrlInfo->Output = f_PID_Calculate(CtrlInfo->PID2, CtrlInfo->PID1->Output, Measure_2) + CtrlInfo->Feedforward;
        }
    }
}

// void DJIMotorGrouping(MotorCtrl_Info_Typedef *group[4], MotorCtrl_Info_Typedef *Motor1, MotorCtrl_Info_Typedef *Motor2,
//                       MotorCtrl_Info_Typedef *Motor3, MotorCtrl_Info_Typedef *Motor4)
// {
//     group[0] = Motor1;
//     group[1] = Motor2;
//     group[2] = Motor3;
//     group[3] = Motor4;
// }

// void DJIMotorGroupTx(MotorCtrl_Info_Typedef *group[4], uint8_t buffer[8], CAN_TypeDef *Instance, uint32_t StdId)
// {
//     buffer[0] = (uint8_t)(group[0]->Output >> 8);
//     buffer[1] = (uint8_t)(group[0]->Output);
//     buffer[2] = (uint8_t)(group[1]->Output >> 8);
//     buffer[3] = (uint8_t)(group[1]->Output);
//     buffer[4] = (uint8_t)(group[2]->Output >> 8);
//     buffer[5] = (uint8_t)(group[2]->Output);
//     buffer[6] = (uint8_t)(group[3]->Output >> 8);
//     buffer[7] = (uint8_t)(group[3]->Output);

//     USER_CAN_TxMessage(Instance, StdId, buffer, 8);
// }

void DJIMotorCANRxInit(DJI_Motor_Info_Typedef *motorInfo, uint32_t RxStdId, DJI_Motor_Type_e type)
{
    motorInfo->CANFrame.RxStdId = RxStdId;
    motorInfo->Type = type;
}
/**************************************大疆**************************************/

/**************************************达妙**************************************/

float uint_to_float(int x_int, float x_min, float x_max, int bits)
{
    /// converts unsigned int to float, given range and number of bits ///
    float span = x_max - x_min;
    float offset = x_min;
    return ((float)x_int) * span / ((float)((1 << bits) - 1)) + offset;
}

int float_to_uint(float x, float x_min, float x_max, int bits)
{
    /// Converts a float to an unsigned int, given range and number of bits ///
    float span = x_max - x_min;
    float offset = x_min;
    return (int)((x - offset) * ((float)((1 << bits) - 1)) / span);
}

void DMMotorCANInit(DM_Motor_Info_Typedef *motorInfo, CAN_TypeDef *CANx, uint32_t TxStdId, uint32_t RxStdId, DM_Motor_Type_e type)
{
    motorInfo->CANx = CANx;
    motorInfo->CANFrame.RxStdId = RxStdId;
    motorInfo->CANFrame.TxStdId = TxStdId;
    motorInfo->Type = type;
}

void DMMotorFeedback(uint32_t *StdId, uint8_t *rxBuf, DM_Motor_Info_Typedef *DM_Motor)
{
    /* check the StdId */
    if (*StdId != DM_Motor->CANFrame.RxStdId)
        return;

    /* transforms the general motor data */
    DM_Motor->Data.ID = rxBuf[0] & 0xFF;
    DM_Motor->Data.Error = (rxBuf[0] >> 4) & 0xFF;
    DM_Motor->Data.rx.angle = (uint16_t)((rxBuf[1] << 8) | rxBuf[2]);
    DM_Motor->Data.Angle = DMJ4310TransformAngle * uint_to_float(DM_Motor->Data.rx.angle, DM_P_MIN, DM_P_MAX, 16);
    DM_Motor->Data.rx.velocity = (uint16_t)((rxBuf[3] << 4) | (rxBuf[4] >> 4));
    DM_Motor->Data.Velocity = uint_to_float(DM_Motor->Data.rx.velocity, DM_V_MIN, DM_V_MAX, 12);
    DM_Motor->Data.rx.torque = (uint16_t)(((rxBuf[4] << 8) & 0xFF) | rxBuf[5]);
    DM_Motor->Data.Torque = uint_to_float(DM_Motor->Data.rx.torque, DM_T_MIN, DM_T_MAX, 12);
    DM_Motor->Data.MOS_Temperature = (float)rxBuf[6];
    DM_Motor->Data.Rotor_Temperature = (float)rxBuf[7];
}

void DMMotorEnable(DM_Motor_Info_Typedef *motorInfo)
{
    motorInfo->txBuf[0] = 0xFF;
    motorInfo->txBuf[1] = 0xFF;
    motorInfo->txBuf[2] = 0xFF;
    motorInfo->txBuf[3] = 0xFF;
    motorInfo->txBuf[4] = 0xFF;
    motorInfo->txBuf[5] = 0xFF;
    motorInfo->txBuf[6] = 0xFF;
    motorInfo->txBuf[7] = 0xFC;

    USER_CAN_TxMessage(motorInfo->CANx, motorInfo->CANFrame.TxStdId, motorInfo->txBuf, 8);

    motorInfo->Enable_flag = true;
}

void DMMotorStart(DM_Motor_Info_Typedef *motorInfo, float Position, float Velocity, float Kp, float Kd, float Torque)
{
    DM_Motor_Send_Typedef send_mailbox;
    send_mailbox.Position_des = float_to_uint(Position, DM_P_MIN, DM_P_MAX, 16);
    send_mailbox.Velocity_des = float_to_uint(Velocity, DM_V_MIN, DM_V_MAX, 12);
    send_mailbox.Torque_des = float_to_uint(Torque / 1000.f, DM_T_MIN, DM_T_MAX, 12);
    send_mailbox.Kp_des = Kp;
    send_mailbox.Kd_des = Kd;

    motorInfo->txBuf[0] = (uint8_t)(send_mailbox.Position_des >> 8);
    motorInfo->txBuf[1] = (uint8_t)(send_mailbox.Position_des);
    motorInfo->txBuf[2] = (uint8_t)(send_mailbox.Velocity_des >> 4);
    motorInfo->txBuf[3] = (uint8_t)(((send_mailbox.Velocity_des & 0xF) << 4) | (send_mailbox.Kp_des >> 8));
    motorInfo->txBuf[4] = (uint8_t)(send_mailbox.Kp_des);
    motorInfo->txBuf[5] = (uint8_t)(send_mailbox.Kd_des >> 4);
    motorInfo->txBuf[6] = (uint8_t)(((send_mailbox.Kd_des & 0xF) << 4) | (send_mailbox.Torque_des >> 8));
    motorInfo->txBuf[7] = (uint8_t)(send_mailbox.Torque_des);

    USER_CAN_TxMessage(motorInfo->CANx, motorInfo->CANFrame.TxStdId, motorInfo->txBuf, 8);
}

void DMMotorDisable(DM_Motor_Info_Typedef *motorInfo)
{
    motorInfo->txBuf[0] = 0xFF;
    motorInfo->txBuf[1] = 0xFF;
    motorInfo->txBuf[2] = 0xFF;
    motorInfo->txBuf[3] = 0xFF;
    motorInfo->txBuf[4] = 0xFF;
    motorInfo->txBuf[5] = 0xFF;
    motorInfo->txBuf[6] = 0xFF;
    motorInfo->txBuf[7] = 0xFD;

    USER_CAN_TxMessage(motorInfo->CANx, motorInfo->CANFrame.TxStdId, motorInfo->txBuf, 8);

    motorInfo->Enable_flag = false;
}

void DMMotorSetZeroPoint(DM_Motor_Info_Typedef *motorInfo)
{
    motorInfo->txBuf[0] = 0xFF;
    motorInfo->txBuf[1] = 0xFF;
    motorInfo->txBuf[2] = 0xFF;
    motorInfo->txBuf[3] = 0xFF;
    motorInfo->txBuf[4] = 0xFF;
    motorInfo->txBuf[5] = 0xFF;
    motorInfo->txBuf[6] = 0xFF;
    motorInfo->txBuf[7] = 0xFE;

    USER_CAN_TxMessage(motorInfo->CANx, motorInfo->CANFrame.TxStdId, motorInfo->txBuf, 8);
}

void DMMotorClearError(DM_Motor_Info_Typedef *motorInfo)
{
    motorInfo->txBuf[0] = 0xFF;
    motorInfo->txBuf[1] = 0xFF;
    motorInfo->txBuf[2] = 0xFF;
    motorInfo->txBuf[3] = 0xFF;
    motorInfo->txBuf[4] = 0xFF;
    motorInfo->txBuf[5] = 0xFF;
    motorInfo->txBuf[6] = 0xFF;
    motorInfo->txBuf[7] = 0xFB;

    USER_CAN_TxMessage(motorInfo->CANx, motorInfo->CANFrame.TxStdId, motorInfo->txBuf, 8);
}

void DMMotorCtrl(DM_MotorMode_e motorMode, DM_Motor_Info_Typedef *motorInfo, float Position, float Velocity, float Kp, float Kd, float Torque)
{

    switch (motorMode)
    {
    case DM_START:
    {
        if (motorInfo->Enable_flag != true)
        {
            DMMotorEnable(motorInfo);
        }
        else if (remote_ctrl.rc_lost == true)
            DMMotorDisable(motorInfo);

        DMMotorStart(motorInfo, Position, Velocity, Kp, Kd, Torque);
    }
    break;

    case DM_Enable:
        DMMotorEnable(motorInfo);
        break;
    case DM_Disable:
        DMMotorDisable(motorInfo);
        break;
    case DM_SetZeroPoint:
        DMMotorSetZeroPoint(motorInfo);
        break;
    case DM_ClearError:
        DMMotorClearError(motorInfo);
        break;
    }
}

/**************************************达妙**************************************/
