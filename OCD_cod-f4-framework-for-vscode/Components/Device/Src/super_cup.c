/**
 * @file super_cup.c
 * @brief 超级电容管理模块实现
 * @details 该模块实现了超级电容的初始化、数据更新等功能
 * @author Gao Xing
 * @date 2025-02-14
 * @version v1.0
 */

#include "super_cup.h"
#include "referee_system.h"
#include "bsp_can.h"
#include <stdlib.h>
#include <string.h>

static SuperCup_Instance_s *super_cup_instance = NULL;

/**
 * @brief 处理CAN接收到的超级电容数据
 * @param[in] can_instance CAN实例指针
 * @note 该函数将接收到的CAN数据解析为超级电容的功率测量值和容量信息
 */
static void getSuperCupInfo(CAN_Instance *can_instance)
{
    uint16_t chassis_power_buff;
    uint16_t battery_voltage_buff;
    uint8_t cap_max_power_buff;
    uint8_t cup_capacity;

    chassis_power_buff = (uint16_t)(can_instance->rx_data[0] << 8 | can_instance->rx_data[1]);
    battery_voltage_buff = (uint16_t)(can_instance->rx_data[2] << 8 | can_instance->rx_data[3]);
    cap_max_power_buff = can_instance->rx_data[4];
    cup_capacity = can_instance->rx_data[5];

    super_cup_instance->chassis_power_measure = chassis_power_buff;
    super_cup_instance->battery_voltage = battery_voltage_buff;
    super_cup_instance->cap_max_power = cap_max_power_buff;
    super_cup_instance->cup_capacity = cup_capacity;
}

/**
 * @brief 初始化超级电容实例
 * @param[in] config 超级电容初始化配置结构体指针
 * @return SuperCup_Instance_s* 成功返回实例指针，失败返回NULL
 * @note 该函数会分配内存并初始化CAN通信
 */
SuperCup_Instance_s *initSuperCup(SuperCup_Init_Config_s *config)
{
    SuperCup_Instance_s *super_cup = (SuperCup_Instance_s *)malloc(sizeof(SuperCup_Instance_s));
    if (super_cup == NULL)
    {
        return NULL;
    }
    memset(super_cup, 0, sizeof(SuperCup_Instance_s));

    config->can_config.onCANRevMsg = getSuperCupInfo;
    super_cup->can_instance = initCANInstance(&config->can_config);

    super_cup_instance = super_cup;

    return super_cup;
}

/**
 * @brief 更新超级电容信息
 * @param[in] cup 超级电容实例指针
 * @details 该函数从裁判系统获取底盘功率限制和缓冲能量，并通过CAN发送给超级电容
 */
void updateSuperCupInfo(SuperCup_Instance_s *cup)
{
    uint16_t chassis_power_limit;
    uint16_t chassis_buffer_energy;
    chassis_power_limit = Referee_Info.robot_status.chassis_power_limit;
    chassis_buffer_energy = Referee_Info.power_heat_data.buffer_energy;

    cup->can_instance->tx_data[0] = (uint8_t)(chassis_power_limit >> 8);
    cup->can_instance->tx_data[1] = (uint8_t)(chassis_power_limit);
    cup->can_instance->tx_data[2] = (uint8_t)(chassis_buffer_energy >> 8);
    cup->can_instance->tx_data[3] = (uint8_t)(chassis_buffer_energy);

    sendCANMsg(cup->can_instance);
}
