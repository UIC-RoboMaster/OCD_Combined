/**
 * @file motor.c
 * @brief 电机控制模块实现.
 * @author Gao Xing
 * @date 2025/2/12
 * @version 1.1
 *
 *  @note
 * - 使用面向对象方式封装
 * - 支持DJI、DM系列电机控制
 * - 支持功率控制
 *
 * @see https://gitee.com/hnuyuelurm/basic_framework/tree/master/modules/motor
 * 		参考自湖南大学跃鹿战队开源框架
 */

#include "motor.h"
#include "INS_Task.h"
#include "remote_control.h"
#include "bsp_buzzer.h"
#include "power_ctrl.h"
#include <stdbool.h>

static DJI_Motor_Instance_s *dji_motor_instance[DJI_MOTOR_MAX_CNT] = {NULL};
static uint8_t dji_idx;

static CAN_Instance dji_motor_send_group[6] = {
    [0] = {.hcan = &hcan1, .tx_header.StdId = 0x200, .tx_header.IDE = CAN_ID_STD, .tx_header.RTR = CAN_RTR_DATA, .tx_header.DLC = 0x08, .tx_data = {0}},
    [1] = {.hcan = &hcan1, .tx_header.StdId = 0x1ff, .tx_header.IDE = CAN_ID_STD, .tx_header.RTR = CAN_RTR_DATA, .tx_header.DLC = 0x08, .tx_data = {0}},
    [2] = {.hcan = &hcan1, .tx_header.StdId = 0x2ff, .tx_header.IDE = CAN_ID_STD, .tx_header.RTR = CAN_RTR_DATA, .tx_header.DLC = 0x08, .tx_data = {0}},
    [3] = {.hcan = &hcan2, .tx_header.StdId = 0x200, .tx_header.IDE = CAN_ID_STD, .tx_header.RTR = CAN_RTR_DATA, .tx_header.DLC = 0x08, .tx_data = {0}},
    [4] = {.hcan = &hcan2, .tx_header.StdId = 0x1ff, .tx_header.IDE = CAN_ID_STD, .tx_header.RTR = CAN_RTR_DATA, .tx_header.DLC = 0x08, .tx_data = {0}},
    [5] = {.hcan = &hcan2, .tx_header.StdId = 0x2ff, .tx_header.IDE = CAN_ID_STD, .tx_header.RTR = CAN_RTR_DATA, .tx_header.DLC = 0x08, .tx_data = {0}},
};
static uint8_t send_group_enable_flag[6];

static DM_Motor_Instance_s *dm_motor_instance[DM_MOTOR_MAX_CNT] = {NULL};
static uint8_t dm_idx;

static PowerCtrl_Instance_s *power_ctrl_instance = NULL;
static DJI_Motor_Instance_s *chassis_motors[4] = {NULL};
static int8_t chassis_motor_map[4] = {-1}; // -1表示非底盘电机
static uint8_t power_ctrl_motor_cnt = 0;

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
 * @brief  transform the encoder(0-8192) to anglesum(3.4E38)
 * @param  *measure        pointer to a DJI_Motor_Measure_s structure that
 *					             contains the infomation for the specified motor
 * @param  torque_ratio the specified motor torque ratio
 * @param  MAXencoder   the specified motor max encoder number
 * @retval anglesum
 */
static float encoder_to_anglesum(DJI_Motor_Measure_s *measure, float torque_ratio, uint16_t MAXencoder)
{
    float res1 = 0, res2 = 0;

    if (measure == NULL)
        return 0;

    /* Judge the motor Initlized */
    if (measure->Initlized_anglesum != true)
    {
        /* update the last encoder */
        measure->last_encoder_anglesum = measure->encoder;

        /* reset the angle */
        measure->angle_sum = 0;

        /* Set the init flag */
        measure->Initlized_anglesum = true;
    }

    /* get the possiable min encoder err */
    if (measure->encoder < measure->last_encoder_anglesum)
    {
        res1 = measure->encoder - measure->last_encoder_anglesum + MAXencoder;
    }
    else if (measure->encoder > measure->last_encoder_anglesum)
    {
        res1 = measure->encoder - measure->last_encoder_anglesum - MAXencoder;
    }
    res2 = measure->encoder - measure->last_encoder_anglesum;

    /* update the last encoder */
    measure->last_encoder_anglesum = measure->encoder;

    /* transforms the encoder data to tolangle */
    if (fabsf(res1) > fabsf(res2))
    {
        measure->angle_sum += (float)res2 / (MAXencoder * torque_ratio) * 360.f;
    }
    else
    {
        measure->angle_sum += (float)res1 / (MAXencoder * torque_ratio) * 360.f;
    }

    return measure->angle_sum;
}
//------------------------------------------------------------------------------

/**
 * @brief  transform the encoder(0-8192) to angle(-180-180)
 * @param  *measure        pointer to a DJI_Motor_Measure_s structure that
 *					             contains the infomation for the specified motor
 * @param  torque_ratio the specified motor torque ratio
 * @param  MAXencoder   the specified motor max encoder number
 * @retval angle
 */
static float encoder_to_angle(DJI_Motor_Measure_s *measure, float torque_ratio, uint16_t MAXencoder)
{
    float encoder_err = 0.f;

    /* check the motor init */
    if (measure->Initlized_angle != true)
    {
        /* update the last encoder */
        measure->last_encoder_angle = measure->encoder;

        /* reset the angle */
        measure->angle = measure->encoder / (MAXencoder * torque_ratio) * 360.f;

        /* config the init flag */
        measure->Initlized_angle = true;
    }

    encoder_err = measure->encoder - measure->last_encoder_angle;

    /* 0 -> MAXencoder */
    if (encoder_err > MAXencoder * 0.5f)
    {
        measure->angle += (float)(encoder_err - MAXencoder) / (MAXencoder * torque_ratio) * 360.f;
    }
    /* MAXencoder-> 0 */
    else if (encoder_err < -MAXencoder * 0.5f)
    {
        measure->angle += (float)(encoder_err + MAXencoder) / (MAXencoder * torque_ratio) * 360.f;
    }
    else
    {
        measure->angle += (float)(encoder_err) / (MAXencoder * torque_ratio) * 360.f;
    }

    /* update the last encoder */
    measure->last_encoder_angle = measure->encoder;

    /* loop constrain */
    measure->angle = f_loop_constrain(measure->angle, -180.f, 180.f);

    return measure->angle;
}
//------------------------------------------------------------------------------

/**
 * @brief  Convert an unsigned integer to a float, given range and number of bits.
 * @param  x_int  The unsigned integer to convert.
 * @param  x_min  The minimum value of the range.
 * @param  x_max  The maximum value of the range.
 * @param  bits   The number of bits.
 * @retval The converted float value.
 */
static float uint_to_float(int x_int, float x_min, float x_max, int bits)
{
    /// converts unsigned int to float, given range and number of bits ///
    float span = x_max - x_min;
    float offset = x_min;
    return ((float)x_int) * span / ((float)((1 << bits) - 1)) + offset;
}
//------------------------------------------------------------------------------

/**
 * @brief  Convert a float to an unsigned integer, given range and number of bits.
 * @param  x      The float to convert.
 * @param  x_min  The minimum value of the range.
 * @param  x_max  The maximum value of the range.
 * @param  bits   The number of bits.
 * @retval The converted unsigned integer value.
 */
static int float_to_uint(float x, float x_min, float x_max, int bits)
{
    /// Converts a float to an unsigned int, given range and number of bits ///
    float span = x_max - x_min;
    float offset = x_min;
    return (int)((x - offset) * ((float)((1 << bits) - 1)) / span);
}
//------------------------------------------------------------------------------

/**
 * @brief  Get the measurement data for the DJI motor from the CAN instance.
 * @param  instance Pointer to the CAN instance.
 * @retval None.
 */
static void getDJIMotorMeasure(CAN_Instance *instance)
{
    DJI_Motor_Instance_s *motor = (DJI_Motor_Instance_s *)instance->id;
    DJI_Motor_Measure_s *measure = &motor->measure;
    uint8_t *rx_buff = instance->rx_data;

    measure->temperature = rx_buff[6];
    measure->encoder = ((int16_t)rx_buff[0] << 8 | (int16_t)rx_buff[1]);
    measure->velocity = ((int16_t)rx_buff[2] << 8 | (int16_t)rx_buff[3]);
    measure->current = ((int16_t)rx_buff[4] << 8 | (int16_t)rx_buff[5]);

    switch (motor->motor_type)
    {
    case DJI_M2006:
    {
        measure->angle = encoder_to_angle(measure, 36.f, 8192);
        measure->angle_sum = encoder_to_anglesum(measure, 36.f, 8192);
    }
    break;
    case DJI_M3508:
    {
        measure->angle = encoder_to_angle(measure, 3591.f / 187.f, 8192);
        measure->angle_sum = encoder_to_anglesum(measure, 3591.f / 187.f, 8192);
    }
    break;
    case DJI_GM6020:
    {
        measure->angle = encoder_to_angle(measure, 1.f, 8192);
        measure->angle_sum = encoder_to_anglesum(measure, 1.f, 8192);
    }
    default:
        break;
    }
}
//------------------------------------------------------------------------------

/**
 * @brief  Grouping DJI motors.
 * @param  config  Pointer to the DJI motor initialization configuration.
 * @retval The group index.
 */
static uint8_t groupingDJIMotor(DJI_Motor_Init_Config_s *config)
{
    uint8_t MAX_MOTORS_PER_GROUP = 4;
    static uint8_t group_counts[6] = {0};
    uint8_t group_index = 0;

    if (config->motor_type == DJI_M3508 || DJI_M2006)
    {
        if (config->can_config.hcan == &hcan1 && config->can_config.tx_id == 0x200)
        {
            group_index = 0;
            send_group_enable_flag[0] = 1;
        }
        else if (config->can_config.hcan == &hcan1 && config->can_config.tx_id == 0x1ff)
        {
            group_index = 1;
            send_group_enable_flag[1] = 1;
        }
        else if (config->can_config.hcan == &hcan2 && config->can_config.tx_id == 0x200)
        {
            group_index = 3;
            send_group_enable_flag[3] = 1;
        }
        else if (config->can_config.hcan == &hcan2 && config->can_config.tx_id == 0x1ff)
        {
            group_index = 4;
            send_group_enable_flag[4] = 1;
        }
    }
    if (config->motor_type == DJI_GM6020)
    {
        if (config->can_config.hcan == &hcan1 && config->can_config.tx_id == 0x1ff)
        {
            group_index = 1;
            send_group_enable_flag[1] = 1;
        }
        else if (config->can_config.hcan == &hcan1 && config->can_config.tx_id == 0x2ff)
        {
            group_index = 2;
            send_group_enable_flag[2] = 1;
        }
        else if (config->can_config.hcan == &hcan2 && config->can_config.tx_id == 0x1ff)
        {
            group_index = 4;
            send_group_enable_flag[4] = 1;
        }
        else if (config->can_config.hcan == &hcan2 && config->can_config.tx_id == 0x2ff)
        {
            group_index = 5;
            send_group_enable_flag[5] = 1;
        }
    }

    if (++group_counts[group_index] > MAX_MOTORS_PER_GROUP)
    {
        ItsMyGo();
    }

    return group_index;
}
//------------------------------------------------------------------------------

/**
 * @brief  Initialize a DJI motor instance.
 * @param  config  Pointer to the DJI motor initialization configuration.
 * @retval Pointer to the initialized DJI motor instance.
 */
DJI_Motor_Instance_s *initDJIMotor(DJI_Motor_Init_Config_s *config)
{
    if (config == NULL)
    {
        return NULL;
    }

    if (dji_idx >= DJI_MOTOR_MAX_CNT)
    {
        return NULL;
    }

    DJI_Motor_Instance_s *instance = (DJI_Motor_Instance_s *)malloc(sizeof(DJI_Motor_Instance_s));
    if (instance == NULL)
    {
        return NULL;
    }
    memset(instance, 0, sizeof(DJI_Motor_Instance_s));

    config->can_config.onCANRevMsg = getDJIMotorMeasure;
    config->can_config.id = instance;
    instance->can_instance = initCANInstance(&config->can_config);
    instance->motor_type = config->motor_type;
    instance->control_config = config->control_config;
    instance->group_index = groupingDJIMotor(config);

    if (config->control_config.closedloop_type == VELOCITY_LOOP)
    {
        PID_Init(&instance->controller.pid_velocity, PID_POSITION, config->control_config.controller_para.velocity, config->control_config.controller_para.improve_velocity);
    }
    if (config->control_config.closedloop_type == ANGLE_AND_VELOCITY_LOOP)
    {
        PID_Init(&instance->controller.pid_velocity, PID_POSITION, config->control_config.controller_para.velocity, config->control_config.controller_para.improve_velocity);
        PID_Init(&instance->controller.pid_angle, PID_POSITION, config->control_config.controller_para.angle, config->control_config.controller_para.improve_angle);
    }

    dji_motor_instance[dji_idx] = instance;

    // 检查当前电机是否启用功率控制
    if (config->control_config.power_ctrl_flag == POWER_CONTROL_ENABLE)
    {
        // 记录该电机在dji_motor_instance中的索引
        chassis_motor_map[power_ctrl_motor_cnt] = dji_idx;
        // 保存到底盘电机数组
        chassis_motors[power_ctrl_motor_cnt] = instance;
        power_ctrl_motor_cnt++;

        // 当集齐4个启用功率控制的电机时
        if (power_ctrl_motor_cnt == 4)
        {
            power_ctrl_instance = initPowerController(&config->control_config.controller_para.power_ctrl_param);
        }
        if (power_ctrl_motor_cnt > 4)
            ItsMyGo(); // 麦轮底盘，电机数量还能超过4个？
    }

    dji_idx++;

    return instance;
}
//------------------------------------------------------------------------------

/**
 * @brief  Control DJI motors.
 * @retval None.
 */
void controlDJIMotor(void)
{
    DJI_Motor_Instance_s *motor;
    DJI_Motor_Measure_s *measure;
    Motor_Controller_Instance_s *controller;
    Motor_Control_Config_s *control_config;
    float pid_measure, pid_target, pid_output = 0;
    float final_outputs[DJI_MOTOR_MAX_CNT] = {0}; // 存储所有电机的最终输出
    int16_t can_tx_data;
    uint8_t motor_group, motor_id;

    // 1. 计算PID输出
    for (uint8_t i = 0; i < dji_idx; ++i)
    {
        motor = dji_motor_instance[i];
        measure = &motor->measure;
        controller = &motor->controller;
        control_config = &motor->control_config;
        pid_target = controller->target;

        // 1.1 角度环计算
        if ((control_config->closedloop_type & ANGLE_LOOP) && (control_config->closedloop_type & VELOCITY_LOOP))
        {
            if (control_config->angle_feedback_type == ENCODER)
            {
                pid_measure = measure->angle;
                pid_output = f_PID_Calculate(&controller->pid_angle, pid_target, pid_measure);
            }
            else if (control_config->angle_feedback_type == IMU_YAW)
            {
                pid_measure = INS_Info.Yaw_Angle;
                pid_output = f_PID_Calculate(&controller->pid_angle, pid_target, pid_measure);
            }
            else if (control_config->angle_feedback_type == IMU_PITCH)
            {
                pid_measure = INS_Info.Pitch_Angle;
                pid_output = f_PID_Calculate(&controller->pid_angle, pid_target, pid_measure);
            }
            else if (control_config->angle_feedback_type == IMU_ROLL)
            {
                pid_measure = INS_Info.Roll_Angle;
                pid_output = f_PID_Calculate(&controller->pid_angle, pid_target, pid_measure);
            }
            else if (control_config->angle_feedback_type == OTHER)
            {
                pid_measure = *controller->angle_feedback_ptr;
                pid_output = f_PID_Calculate(&controller->pid_angle, pid_target, pid_measure);
            }
        }

        // 1.2 速度环计算
        if (control_config->closedloop_type & VELOCITY_LOOP)
        {
            pid_target = control_config->closedloop_type & ANGLE_LOOP ? pid_output : pid_target;

            if (control_config->velocity_feedback_type == ENCODER)
            {
                pid_measure = measure->velocity;
                pid_output = f_PID_Calculate(&controller->pid_velocity, pid_target, pid_measure);
            }
            else if (control_config->velocity_feedback_type == IMU_YAW)
            {
                pid_measure = INS_Info.Yaw_Gyro;
                pid_output = f_PID_Calculate(&controller->pid_velocity, pid_target, pid_measure);
            }
            else if (control_config->velocity_feedback_type == IMU_PITCH)
            {
                pid_measure = INS_Info.Pitch_Gyro;
                pid_output = f_PID_Calculate(&controller->pid_velocity, pid_target, pid_measure);
            }
            else if (control_config->velocity_feedback_type == IMU_ROLL)
            {
                pid_measure = INS_Info.Roll_Gyro;
                pid_output = f_PID_Calculate(&controller->pid_velocity, pid_target, pid_measure);
            }
            else if (control_config->velocity_feedback_type == OTHER)
            {
                pid_measure = *controller->velocity_feedback_ptr;
                pid_output = f_PID_Calculate(&controller->pid_velocity, pid_target, pid_measure);
            }
        }

        // 1.3 保存原始PID输出
        final_outputs[i] = pid_output;
    }

    // 2. 功率控制计算
    if (power_ctrl_instance != NULL)
    {
        startPowerCtrlMecanum(power_ctrl_instance, chassis_motors);

        // 使用映射表直接更新底盘电机输出
        for (uint8_t i = 0; i < 4; i++)
        {
            if (chassis_motor_map[i] >= 0 && chassis_motor_map[i] < DJI_MOTOR_MAX_CNT)
            {
                final_outputs[chassis_motor_map[i]] = power_ctrl_instance->output[i];
            }
        }
    }

    // 3. 输出处理和CAN消息打包
    for (uint8_t i = 0; i < dji_idx; ++i)
    {
        motor = dji_motor_instance[i];
        control_config = &motor->control_config;

        // 3.1 反转标志处理
        if (control_config->reverse_flag == REVERSE_ON)
        {
            final_outputs[i] *= -1;
        }

        // 3.2 使能标志处理
        if (motor->enable_flag == DJI_DISABLE)
        {
            final_outputs[i] = 0;
        }

        // 3.3 CAN消息打包
        can_tx_data = (int16_t)final_outputs[i];
        motor_group = motor->group_index;
        motor_id = motor->can_instance->rx_id - 0x200 - 1;
        dji_motor_send_group[motor_group].tx_data[2 * motor_id] = (uint8_t)(can_tx_data >> 8);
        dji_motor_send_group[motor_group].tx_data[2 * motor_id + 1] = (uint8_t)(can_tx_data & 0xff);
    }

    // 4. 发送CAN消息
    for (uint8_t i = 0; i < 6; ++i)
    {
        if (send_group_enable_flag[i])
        {
            sendCANMsg(&dji_motor_send_group[i]);
        }
    }
}
//------------------------------------------------------------------------------

/**
 * @brief  Set the reference value for the DJI motor.
 * @param  motor Pointer to the DJI motor instance.
 * @param  ref   The reference value to set.
 * @retval None.
 */
void setDJIMotorRef(DJI_Motor_Instance_s *motor, float ref)
{
    motor->controller.target = ref;
}
//------------------------------------------------------------------------------

/**
 * @brief  Set the DJI motor enable flag.
 * @param  motor Pointer to the DJI motor instance.
 * @param  flag  The enable flag to set.
 * @retval None.
 */
void setDJIMotorEnableFlag(DJI_Motor_Instance_s *motor, DJI_Motor_Enable_Flag_e flag)
{
    motor->enable_flag = flag;
}
//------------------------------------------------------------------------------

/**
 * @brief  Change the feedback type for the DJI motor.
 * @param  motor     Pointer to the DJI motor instance.
 * @param  loop      The closed-loop type (VELOCITY_LOOP or ANGLE_LOOP).
 * @param  feedback  The feedback type to set.
 * @retval None.
 */
void changeDJIMotorFeedback(DJI_Motor_Instance_s *motor, Motor_ClosedLoop_Type_e loop, Motor_Controller_Measure_e feedback)
{
    if (loop == VELOCITY_LOOP)
    {
        motor->control_config.velocity_feedback_type = feedback;
    }
    else if (loop == ANGLE_LOOP)
    {
        motor->control_config.angle_feedback_type = feedback;
    }
    else
        while (1)
            ItsMyGo();
}
//------------------------------------------------------------------------------

/**
 * @brief  Start the DM motor with the given configuration.
 * @param  motor Pointer to the DM motor instance.
 * @retval None.
 */
static void startDMMotor(DM_Motor_Instance_s *motor)
{
    DM_Motor_MIT_Config_s *mit_config;
    DM_Motor_Send_s send;
    mit_config = &motor->mit_config;

    send.position_des = float_to_uint(mit_config->position, DM_P_MIN, DM_P_MAX, 16);
    send.velocity_des = float_to_uint(mit_config->velocity, DM_V_MIN, DM_V_MAX, 12);
    send.torque_des = float_to_uint(mit_config->torque / 1000.f, DM_T_MIN, DM_T_MAX, 12);
    send.kp_des = mit_config->kp;
    send.kd_des = mit_config->kd;

    motor->can_instance->tx_data[0] = (uint8_t)(send.position_des >> 8);
    motor->can_instance->tx_data[1] = (uint8_t)(send.position_des);
    motor->can_instance->tx_data[2] = (uint8_t)(send.velocity_des >> 4);
    motor->can_instance->tx_data[3] = (uint8_t)(((send.velocity_des & 0xF) << 4) | (send.kp_des >> 8));
    motor->can_instance->tx_data[4] = (uint8_t)(send.kp_des);
    motor->can_instance->tx_data[5] = (uint8_t)(send.kd_des >> 4);
    motor->can_instance->tx_data[6] = (uint8_t)(((send.kd_des & 0xF) << 4) | (send.torque_des >> 8));
    motor->can_instance->tx_data[7] = (uint8_t)(send.torque_des);

    sendCANMsg(motor->can_instance);
}
//------------------------------------------------------------------------------

/**
 * @brief  Enable the DM motor.
 * @param  motor Pointer to the DM motor instance.
 * @retval None.
 */
static void enableDMMotor(DM_Motor_Instance_s *motor)
{
    motor->can_instance->tx_data[0] = 0xff;
    motor->can_instance->tx_data[1] = 0xff;
    motor->can_instance->tx_data[2] = 0xff;
    motor->can_instance->tx_data[3] = 0xff;
    motor->can_instance->tx_data[4] = 0xff;
    motor->can_instance->tx_data[5] = 0xff;
    motor->can_instance->tx_data[6] = 0xff;
    motor->can_instance->tx_data[7] = 0xfc;

    sendCANMsg(motor->can_instance);
    motor->enable_flag = true;
}
//------------------------------------------------------------------------------

/**
 * @brief  Disable the DM motor.
 * @param  motor Pointer to the DM motor instance.
 * @retval None.
 */
static void disableDMMotor(DM_Motor_Instance_s *motor)
{
    motor->can_instance->tx_data[0] = 0xff;
    motor->can_instance->tx_data[1] = 0xff;
    motor->can_instance->tx_data[2] = 0xff;
    motor->can_instance->tx_data[3] = 0xff;
    motor->can_instance->tx_data[4] = 0xff;
    motor->can_instance->tx_data[5] = 0xff;
    motor->can_instance->tx_data[6] = 0xff;
    motor->can_instance->tx_data[7] = 0xfd;

    sendCANMsg(motor->can_instance);
    motor->enable_flag = false;
}
//------------------------------------------------------------------------------

/**
 * @brief  Set the zero point for the DM motor.
 * @param  motor Pointer to the DM motor instance.
 * @retval None.
 */
static void setDMMotorZeroPoint(DM_Motor_Instance_s *motor)
{
    motor->can_instance->tx_data[0] = 0xff;
    motor->can_instance->tx_data[1] = 0xff;
    motor->can_instance->tx_data[2] = 0xff;
    motor->can_instance->tx_data[3] = 0xff;
    motor->can_instance->tx_data[4] = 0xff;
    motor->can_instance->tx_data[5] = 0xff;
    motor->can_instance->tx_data[6] = 0xff;
    motor->can_instance->tx_data[7] = 0xfe;

    sendCANMsg(motor->can_instance);
}
//------------------------------------------------------------------------------

/**
 * @brief   Clear the error state of the DM motor.
 * @param  motor Pointer to the DM motor instance.
 * @retval None.
 */
static void clearDMMotorError(DM_Motor_Instance_s *motor)
{
    motor->can_instance->tx_data[0] = 0xff;
    motor->can_instance->tx_data[1] = 0xff;
    motor->can_instance->tx_data[2] = 0xff;
    motor->can_instance->tx_data[3] = 0xff;
    motor->can_instance->tx_data[4] = 0xff;
    motor->can_instance->tx_data[5] = 0xff;
    motor->can_instance->tx_data[6] = 0xff;
    motor->can_instance->tx_data[7] = 0xfb;

    sendCANMsg(motor->can_instance);
}
//------------------------------------------------------------------------------

/**
 * @brief  Load the DM motor frame based on the current mode.
 * @param  motor Pointer to the DM motor instance.
 * @retval None.
 */
static void loadDMMotorFrame(DM_Motor_Instance_s *motor)
{
    switch (motor->mode)
    {
    case DM_START:
    {
        if (motor->enable_flag != true)
            enableDMMotor(motor);
        startDMMotor(motor);
    }
    break;

    case DM_Enable:
        enableDMMotor(motor);
        break;
    case DM_Disable:
        disableDMMotor(motor);
        break;
    case DM_SetZeroPoint:
        setDMMotorZeroPoint(motor);
        break;
    case DM_ClearError:
        clearDMMotorError(motor);
        break;
    }
}
//------------------------------------------------------------------------------

/**
 * @brief  Get the measurement data for the DM motor from the CAN instance.
 * @param  instance Pointer to the CAN instance.
 * @retval None.
 */
static void getDMMotorMeasure(CAN_Instance *instance)
{
    DM_Motor_Instance_s *motor = (DM_Motor_Instance_s *)instance->id;
    DM_Motor_Measure_s *measure = &motor->measure;
    uint8_t *rx_buff = instance->rx_data;
    int rx_angle, rx_velocity, rx_torque;

    measure->id = rx_buff[0] & 0xFF;
    measure->error_type = (rx_buff[0] >> 4) & 0xFF;
    rx_angle = (uint16_t)((rx_buff[1] << 8) | rx_buff[2]);
    measure->angle = DMJ4310TransformAngle * uint_to_float(rx_angle, DM_P_MIN, DM_P_MAX, 16);
    rx_velocity = (uint16_t)((rx_buff[3] << 4) | (rx_buff[4] >> 4));
    measure->velocity = uint_to_float(rx_velocity, DM_V_MIN, DM_V_MAX, 12);
    rx_torque = (uint16_t)(((rx_buff[4] << 8) & 0xFF) | rx_buff[5]);
    measure->torque = uint_to_float(rx_torque, DM_T_MIN, DM_T_MAX, 12);
    measure->mos_temperature = (float)rx_buff[6];
    measure->rotor_temperature = (float)rx_buff[7];
}
//------------------------------------------------------------------------------

/**
 * @brief  Initialize a DM motor instance.
 * @param  config  Pointer to the DM motor initialization configuration.
 * @retval Pointer to the initialized DM motor instance.
 */
DM_Motor_Instance_s *initDMMotor(DM_Motor_Init_Config_s *config)
{
    DM_Motor_Instance_s *instance = (DM_Motor_Instance_s *)malloc(sizeof(DM_Motor_Instance_s));
    memset(instance, 0, sizeof(DM_Motor_Instance_s));

    config->can_config.onCANRevMsg = getDMMotorMeasure;
    config->can_config.id = instance;
    instance->can_instance = initCANInstance(&config->can_config);
    instance->motor_type = config->motor_type;
    instance->control_config = config->control_config;
    instance->mit_config = config->mit_config;

    if (config->control_config.closedloop_type == VELOCITY_LOOP)
    {
        PID_Init(&instance->controller.pid_velocity, PID_POSITION, config->control_config.controller_para.velocity, config->control_config.controller_para.improve_velocity);
    }
    if (config->control_config.closedloop_type == ANGLE_AND_VELOCITY_LOOP)
    {
        PID_Init(&instance->controller.pid_velocity, PID_POSITION, config->control_config.controller_para.velocity, config->control_config.controller_para.improve_velocity);
        PID_Init(&instance->controller.pid_angle, PID_POSITION, config->control_config.controller_para.angle, config->control_config.controller_para.improve_angle);
    }

    dm_motor_instance[dm_idx++] = instance;
    return instance;
}
//------------------------------------------------------------------------------

/**
 * @brief  Control the DM motor based on the given parameters.
 * @retval None.
 */
void controlDMMotor(void)
{
    DM_Motor_Instance_s *motor;
    DM_Motor_Measure_s *measure;
    Motor_Controller_Instance_s *controller;
    Motor_Control_Config_s *control_config;
    float pid_measure, pid_target, pid_output = 0;

    for (uint8_t i = 0; i < dm_idx; ++i)
    {
        motor = dm_motor_instance[i];
        measure = &motor->measure;
        controller = &motor->controller;
        control_config = &motor->control_config;
        pid_target = controller->target;

        if ((control_config->closedloop_type & ANGLE_LOOP) && (control_config->closedloop_type & VELOCITY_LOOP))
        {
            if (control_config->angle_feedback_type == ENCODER)
            {
                pid_measure = measure->angle;
                pid_output = f_PID_Calculate(&controller->pid_angle, pid_target, pid_measure);
            }
            else if (control_config->angle_feedback_type == IMU_YAW)
            {
                pid_measure = INS_Info.Yaw_Angle;
                pid_output = f_PID_Calculate(&controller->pid_angle, pid_target, pid_measure);
            }
            else if (control_config->angle_feedback_type == IMU_PITCH)
            {
                pid_measure = INS_Info.Pitch_Angle;
                pid_output = f_PID_Calculate(&controller->pid_angle, pid_target, pid_measure);
            }
            else if (control_config->angle_feedback_type == IMU_ROLL)
            {
                pid_measure = INS_Info.Roll_Angle;
                pid_output = f_PID_Calculate(&controller->pid_angle, pid_target, pid_measure);
            }
            else if (control_config->angle_feedback_type == OTHER)
            {
                pid_measure = *controller->angle_feedback_ptr;
                pid_output = f_PID_Calculate(&controller->pid_angle, pid_target, pid_measure);
            }
        }

        if (control_config->closedloop_type & VELOCITY_LOOP)
        {
            pid_target = control_config->closedloop_type & ANGLE_LOOP ? pid_output : pid_target;

            if (control_config->velocity_feedback_type == ENCODER)
            {
                pid_measure = measure->velocity;
                pid_output = f_PID_Calculate(&controller->pid_velocity, pid_target, pid_measure);
            }
            else if (control_config->velocity_feedback_type == IMU_YAW)
            {
                pid_measure = INS_Info.Yaw_Gyro;
                pid_output = f_PID_Calculate(&controller->pid_velocity, pid_target, pid_measure);
            }
            else if (control_config->velocity_feedback_type == IMU_PITCH)
            {
                pid_measure = INS_Info.Pitch_Gyro;
                pid_output = f_PID_Calculate(&controller->pid_velocity, pid_target, pid_measure);
            }
            else if (control_config->velocity_feedback_type == IMU_ROLL)
            {
                pid_measure = INS_Info.Roll_Gyro;
                pid_output = f_PID_Calculate(&controller->pid_velocity, pid_target, pid_measure);
            }
            else if (control_config->velocity_feedback_type == OTHER)
            {
                pid_measure = *controller->velocity_feedback_ptr;
                pid_output = f_PID_Calculate(&controller->pid_velocity, pid_target, pid_measure);
            }
        }

        if (control_config->reverse_flag == REVERSE_ON)
            pid_output *= -1;

        motor->mit_config.torque = pid_output;
        loadDMMotorFrame(motor);
    }
}
//------------------------------------------------------------------------------

/**
 * @brief  Set the reference value for the DM motor.
 * @param  motor Pointer to the DM motor instance.
 * @param  ref   The reference value to set.
 * @retval None.
 */
void setDMMotorRef(DM_Motor_Instance_s *motor, float ref)
{
    motor->controller.target = ref;
}
//------------------------------------------------------------------------------

/**
 * @brief  Change the feedback type for the DM motor.
 * @param  motor     Pointer to the DM motor instance.
 * @param  loop      The closed-loop type (VELOCITY_LOOP or ANGLE_LOOP).
 * @param  feedback  The feedback type to set.
 * @retval None.
 */
void changeDMMotorFeedback(DM_Motor_Instance_s *motor, Motor_ClosedLoop_Type_e loop, Motor_Controller_Measure_e feedback)
{
    if (loop == VELOCITY_LOOP)
    {
        motor->control_config.velocity_feedback_type = feedback;
    }
    else if (loop == ANGLE_LOOP)
    {
        motor->control_config.angle_feedback_type = feedback;
    }
    else
        while (1)
            ItsMyGo();
}
//------------------------------------------------------------------------------

/**
 * @brief  Set the mode for the DM motor.
 * @param  motor Pointer to the DM motor instance.
 * @param  mode  The mode to set.
 * @retval None.
 */
void setDMMotorMode(DM_Motor_Instance_s *motor, DM_Motor_Mode_e mode)
{
    motor->mode = mode;
}
//------------------------------------------------------------------------------
