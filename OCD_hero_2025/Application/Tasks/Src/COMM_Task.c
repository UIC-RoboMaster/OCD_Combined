#include "COMM_Task.h"
#include "Motion_Task.h"
#include "bsp_can.h"
#include "bsp_uart.h"
#include "referee_system.h"
#include "bsp_dwt.h"
#include "ui.h"

static void TaskInit(void);
static void CANTx(void);
static void sendChassisMsg(void);
static void *B2BCommFailedCallBack(void);
static void Limit_Value(float *Input, float Max, float Min);

#define SHOOT_HEAT_BUFFER 100

comm_info_typedef comm;

vofa_frame_typedef test;

value_monitor_typedef value_monitor;

// static void UI_Init();

TickType_t COMM_Task_SysTick = 0;

void COMM_Task(void const *argument)
{
    /* USER CODE BEGIN COMM_Task */

    TaskInit();

    /* Infinite loop */
    for (;;)
    {
        COMM_Task_SysTick = osKernelSysTick();

        sendChassisMsg();
        CANTx();

        osDelay(1);
    }
    /* USER CODE END COMM_Task */
}

void Limit_Value(float *Input, float Max, float Min)
{
    if ((*Input) < (Min))
    {
        (*Input) = (Min);
    }
    else if ((*Input) > (Max))
    {
        (*Input) = (Max);
    }
}

void TaskInit(void)
{
    comm.from_gimbal.StdId = 0x300;

    DJIMotorCANRxInit(&comm.from_gimbal.yaw, 0x205, DJI_GM6020);

    DJIMotorCANRxInit(&chassis.motor.LF, 0x201, DJI_M3508);
    DJIMotorCANRxInit(&chassis.motor.LB, 0x202, DJI_M3508);
    DJIMotorCANRxInit(&chassis.motor.RB, 0x203, DJI_M3508);
    DJIMotorCANRxInit(&chassis.motor.RF, 0x204, DJI_M3508);
    DJIMotorCANRxInit(&chassis.motor.thrust_L, 0x206, DJI_M3508);
    DJIMotorCANRxInit(&chassis.motor.thrust_R, 0x205, DJI_M3508);
}

void CANTx(void)
{
    // if (!chassis.extra_func.is_lockdown)
    // {
    //     comm.txbuf.CAN2_200[0] = (uint8_t)(chassis.pid.LF.Output >> 8);
    //     comm.txbuf.CAN2_200[1] = (uint8_t)(chassis.pid.LF.Output);
    //     comm.txbuf.CAN2_200[2] = (uint8_t)(chassis.pid.LB.Output >> 8);
    //     comm.txbuf.CAN2_200[3] = (uint8_t)(chassis.pid.LB.Output);
    //     comm.txbuf.CAN2_200[4] = (uint8_t)(chassis.pid.RB.Output >> 8);
    //     comm.txbuf.CAN2_200[5] = (uint8_t)(chassis.pid.RB.Output);
    //     comm.txbuf.CAN2_200[6] = (uint8_t)(chassis.pid.RF.Output >> 8);
    //     comm.txbuf.CAN2_200[7] = (uint8_t)(chassis.pid.RF.Output);
    // }
    // else
    // {
    //     comm.txbuf.CAN2_200[0] = (uint8_t)(chassis.pid.Lockdown_pid_LF.Output >> 8);
    //     comm.txbuf.CAN2_200[1] = (uint8_t)(chassis.pid.Lockdown_pid_LF.Output);
    //     comm.txbuf.CAN2_200[2] = (uint8_t)(chassis.pid.Lockdown_pid_LB.Output >> 8);
    //     comm.txbuf.CAN2_200[3] = (uint8_t)(chassis.pid.Lockdown_pid_LB.Output);
    //     comm.txbuf.CAN2_200[4] = (uint8_t)(chassis.pid.Lockdown_pid_RB.Output >> 8);
    //     comm.txbuf.CAN2_200[5] = (uint8_t)(chassis.pid.Lockdown_pid_RB.Output);
    //     comm.txbuf.CAN2_200[6] = (uint8_t)(chassis.pid.Lockdown_pid_RF.Output >> 8);
    //     comm.txbuf.CAN2_200[7] = (uint8_t)(chassis.pid.Lockdown_pid_RF.Output);
    // }

    if (chassis.extra_func.is_lockdown)
    {
        comm.txbuf.CAN2_200[0] = (uint8_t)(chassis.pid.Lockdown_pid_LF.Output >> 8);
        comm.txbuf.CAN2_200[1] = (uint8_t)(chassis.pid.Lockdown_pid_LF.Output);
        comm.txbuf.CAN2_200[2] = (uint8_t)(chassis.pid.Lockdown_pid_LB.Output >> 8);
        comm.txbuf.CAN2_200[3] = (uint8_t)(chassis.pid.Lockdown_pid_LB.Output);
        comm.txbuf.CAN2_200[4] = (uint8_t)(chassis.pid.Lockdown_pid_RB.Output >> 8);
        comm.txbuf.CAN2_200[5] = (uint8_t)(chassis.pid.Lockdown_pid_RB.Output);
        comm.txbuf.CAN2_200[6] = (uint8_t)(chassis.pid.Lockdown_pid_RF.Output >> 8);
        comm.txbuf.CAN2_200[7] = (uint8_t)(chassis.pid.Lockdown_pid_RF.Output);
    }
    else
    {
        comm.txbuf.CAN2_200[0] = (uint8_t)(PowerCtrl_Info.Output[0] >> 8);
        comm.txbuf.CAN2_200[1] = (uint8_t)(PowerCtrl_Info.Output[0]);
        comm.txbuf.CAN2_200[2] = (uint8_t)(PowerCtrl_Info.Output[1] >> 8);
        comm.txbuf.CAN2_200[3] = (uint8_t)(PowerCtrl_Info.Output[1]);
        comm.txbuf.CAN2_200[4] = (uint8_t)(PowerCtrl_Info.Output[2] >> 8);
        comm.txbuf.CAN2_200[5] = (uint8_t)(PowerCtrl_Info.Output[2]);
        comm.txbuf.CAN2_200[6] = (uint8_t)(PowerCtrl_Info.Output[3] >> 8);
        comm.txbuf.CAN2_200[7] = (uint8_t)(PowerCtrl_Info.Output[3]);
    }

    USER_CAN_TxMessage(CAN2, 0x200, comm.txbuf.CAN2_200, 8);

    // comm.txbuf.CAN2_1FF[0] = (uint8_t)(chassis.pid.thrust_pid_R.Output >> 8);
    // comm.txbuf.CAN2_1FF[1] = (uint8_t)(chassis.pid.thrust_pid_R.Output);
    // comm.txbuf.CAN2_1FF[2] = (uint8_t)(chassis.pid.thrust_pid_L.Output >> 8);
    // comm.txbuf.CAN2_1FF[3] = (uint8_t)(chassis.pid.thrust_pid_L.Output);

    // USER_CAN_TxMessage(CAN2, 0x1FF, comm.txbuf.CAN2_1FF, 8);

    union
    {
        float speed_f;
        uint8_t speed_u8[4];
    } initial_speed_temp;

    initial_speed_temp.speed_f = Referee_System_Info.shoot_data.initial_speed;

    comm.txbuf.CAN1_310[0] = initial_speed_temp.speed_u8[0];
    comm.txbuf.CAN1_310[1] = initial_speed_temp.speed_u8[1];
    comm.txbuf.CAN1_310[2] = initial_speed_temp.speed_u8[2];
    comm.txbuf.CAN1_310[3] = initial_speed_temp.speed_u8[3];
    comm.txbuf.CAN1_310[4] = comm.to_gimbal.init_complate << 7 |
                             //<< 6 | //todo ：1位冗余
                             Referee_System_Info.robot_status.mains_power_gimbal_output << 5 |
                             Referee_System_Info.robot_status.mains_power_shooter_output << 4 |
                             Referee_System_Info.robot_status.mains_power_chassis_output << 3 |
                             comm.to_gimbal.is_dead << 2 |
                             comm.to_gimbal.is_overheat << 1;

    USER_CAN_TxMessage(CAN1, 0x310, comm.txbuf.CAN1_310, 8);

    comm.txbuf.CAN1_211[0] = (uint8_t)(Referee_System_Info.robot_status.chassis_power_limit >> 8);
    comm.txbuf.CAN1_211[1] = (uint8_t)(Referee_System_Info.robot_status.chassis_power_limit);
    comm.txbuf.CAN1_211[2] = (uint8_t)(Referee_System_Info.power_heat_data.buffer_energy >> 8);
    comm.txbuf.CAN1_211[3] = (uint8_t)(Referee_System_Info.power_heat_data.buffer_energy);
    comm.txbuf.CAN1_211[4] = (uint8_t)(super_cap.power_out_flag);

    USER_CAN_TxMessage(CAN2, 0x211, comm.txbuf.CAN1_211, 8);
}

void sendChassisMsg(void)
{
    // chassis.coord.pre1_Vx = comm.from_gimbal.rxbuf[0];
    // chassis.coord.pre1_Vy = comm.from_gimbal.rxbuf[1];

    chassis.coord.pre_Vx = comm.from_gimbal.rxbuf[0];
    chassis.coord.pre_Vy = comm.from_gimbal.rxbuf[1];

    if (Referee_System_Info.robot_status.shooter_barrel_heat_limit - Referee_System_Info.power_heat_data.shooter_42mm_barrel_heat >= SHOOT_HEAT_BUFFER)
    {
        comm.to_gimbal.is_overheat = 0;
    }
    else
    {
        comm.to_gimbal.is_overheat = 1;
    }

    if (Referee_System_Info.robot_status.current_HP == 0)
    {
        comm.to_gimbal.is_dead = 1;
    }
    else
    {
        comm.to_gimbal.is_dead = 0;
    }

    if (Referee_System_Info.power_heat_data.buffer_energy < 10)
    {
        // super_cap.power_out_flag = 0;
        MotorCtrl(false, &chassis.pid.LF, 0, 0, 0, 0);
        MotorCtrl(false, &chassis.pid.LB, 0, 0, 0, 0);
        MotorCtrl(false, &chassis.pid.RB, 0, 0, 0, 0);
        MotorCtrl(false, &chassis.pid.RF, 0, 0, 0, 0);
        MotorCtrl(false, &chassis.pid.Lockdown_pid_LB, 0, 0, 0, 0);
        MotorCtrl(false, &chassis.pid.Lockdown_pid_LF, 0, 0, 0, 0);
        MotorCtrl(false, &chassis.pid.Lockdown_pid_RB, 0, 0, 0, 0);
        MotorCtrl(false, &chassis.pid.Lockdown_pid_RF, 0, 0, 0, 0);
        PowerCtrl_Info.Output[0] = 0;
        PowerCtrl_Info.Output[1] = 0;
        PowerCtrl_Info.Output[2] = 0;
        PowerCtrl_Info.Output[3] = 0;
    }
    else
    {
        if (Referee_System_Info.robot_status.mains_power_chassis_output != 1 || comm.from_gimbal.is_use_supercap == 0)
        {
            super_cap.power_out_flag = 0;
        }
        else if (Referee_System_Info.robot_status.mains_power_chassis_output == 1 && comm.from_gimbal.is_use_supercap == 1)
        {
            super_cap.power_out_flag = 1;
        }
    }

    if (Referee_System_Info.robot_status.mains_power_chassis_output == 1 && Referee_System_Info.game_status.game_progress == 4)
    {
        chassis.extra_func.total_energy += (super_cap.total_power * 0.001f);
        Limit_Value(&chassis.extra_func.total_energy, 20000.f, 0);
        chassis.extra_func.total_energy_percent = (((20000.f - chassis.extra_func.total_energy) / 20000.f) * 100);
    }
    else if (Referee_System_Info.game_status.game_progress == 3)
    {
        static uint32_t game_end_counter = 0;

        if (game_end_counter < 5000)
        {
            game_end_counter++;
        }
        else
        {
            chassis.extra_func.total_energy = 0;
            chassis.extra_func.total_energy_percent = 100.0f;
            game_end_counter = 0;
        }
    }

    chassis.state = (Chassis_State_e)((comm.from_gimbal.rxbuf[2] >> 14) & 0x03);

    comm.from_gimbal.camera_state = (uint8_t)((comm.from_gimbal.rxbuf[2] >> 13) & 0x01);

    comm.from_gimbal.init_request = (uint8_t)((comm.from_gimbal.rxbuf[2] >> 12) & 0x01);

    comm.from_gimbal.is_use_supercap = (uint8_t)((comm.from_gimbal.rxbuf[2] >> 11) & 0x01);

    comm.from_gimbal.is_reset_ui = (uint8_t)((comm.from_gimbal.rxbuf[2] >> 10) & 0x01);

    comm.from_gimbal.gimbal_state = (Gimbal_State_e)((comm.from_gimbal.rxbuf[2] >> 7) & 0x07);

    comm.from_gimbal.trigger_reload = (bool)((comm.from_gimbal.rxbuf[2] >> 6) & 0x01);

    comm.from_gimbal.is_spin_reverse = (bool)((comm.from_gimbal.rxbuf[2] >> 5) & 0x01);

    comm.from_gimbal.is_autoaim_locked = (uint8_t)((comm.from_gimbal.rxbuf[2] >> 4) & 0x01);

    comm.from_gimbal.is_gimbal_locked = (uint8_t)((comm.from_gimbal.rxbuf[2] >> 3) & 0x01);

    comm.from_gimbal.gunpowder_index = (uint8_t)((comm.from_gimbal.rxbuf[2] >> 0) & 0x07);

    // 在接收端解码
    uint8_t int_part = (uint8_t)(comm.from_gimbal.rxbuf[3] >> 8);
    uint8_t decimal_part = (uint8_t)(comm.from_gimbal.rxbuf[3] & 0xFF);

    // 提取符号位
    bool is_negative = (int_part & 0x80) != 0;
    // 移除符号位，获得真正的整数部分
    int_part &= 0x7F;

    // 重建float值
    comm.from_gimbal.pitch_angle = (float)int_part + ((float)decimal_part / 100.0f);
    // 应用符号
    if (is_negative)
        comm.from_gimbal.pitch_angle = -comm.from_gimbal.pitch_angle;

    if (comm.from_gimbal.init_request == 0 && comm.to_gimbal.init_complate == 1)
    {
        comm.to_gimbal.init_complate = 0;
    }

    // comm.from_gimbal.pitch_angle = uint_to_float(comm.from_gimbal.rxbuf[3], -45.0f, 10.0f, 12);

    MonitorValueIncrease(comm.from_gimbal.check_comm_timeout.last_time, comm.from_gimbal.check_comm_timeout.cnt, B2BCommFailedCallBack);
    // VofaSendMsg(&test, PowerCtrl_Info.Power_Max, PowerCtrl_Info.Sum.Power_Sum, super_cap.chassis_power_measure, Referee_System_Info.power_heat_data.buffer_energy, PowerCtrl_Info.Param.K1, PowerCtrl_Info.Param.K2);
    VofaSendMsg(&test, PowerCtrl_Info.Output[0], PowerCtrl_Info.Output[1], PowerCtrl_Info.Output[2], PowerCtrl_Info.Output[3], chassis.extra_func.feedforward[0], chassis.extra_func.feedforward[1]);
}

void *B2BCommFailedCallBack(void)
{
    chassis.state = CHASSIS_DISABLE;
    chassis.coord.pre1_Vx = 0;
    chassis.coord.pre1_Vy = 0;
    chassis.coord.Vw = 0;
    return NULL;
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    /* Prevent unused argument(s) compilation warning */
    UNUSED(GPIO_Pin);

    if (GPIO_Pin == GPIO_PIN_15)
    {
        if (comm.from_gimbal.init_request == 1)
        {
            comm.to_gimbal.init_complate = 1;
            comm.to_gimbal.init_trigger_cnt++;
        }
    }

    /* NOTE: This function Should not be modified, when the callback is needed,
             the HAL_GPIO_EXTI_Callback could be implemented in the user file
     */
}
