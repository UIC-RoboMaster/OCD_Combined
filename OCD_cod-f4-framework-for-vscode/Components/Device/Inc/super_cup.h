/**
 * @file super_cup.h
 * @brief 超级电容管理模块头文件
 * @details 提供超级电容数据的相关结构体定义和函数声明
 * @author Gao Xing
 * @date 2025-02-14
 * @version v1.0
 */

#ifndef SUPER_CUP_H
#define SUPER_CUP_H

#include "bsp_can.h"

/**
 * @brief 超级电容初始化配置结构体
 */
typedef struct
{
    CAN_Init_Config_s can_config; /**< CAN通信配置 */
} SuperCup_Init_Config_s;

/**
 * @brief 超级电容实例结构体
 */
typedef struct
{
    CAN_Instance *can_instance;     /**< CAN实例指针 */
    uint16_t chassis_power_measure; /**< 底盘功率测量值 */
    uint16_t battery_voltage;       /**< 电池电压 */
    uint8_t cup_capacity;           /**< 电容容量百分比 */
    uint8_t cap_max_power;          /**< 电容最大功率 */
} SuperCup_Instance_s;

/**
 * @brief 初始化超级电容实例
 * @param[in] config 超级电容初始化配置结构体指针
 * @return SuperCup_Instance_s* 成功返回实例指针，失败返回NULL
 * @note 该函数会分配内存并初始化CAN通信
 */
SuperCup_Instance_s *initSuperCup(SuperCup_Init_Config_s *config);

/**
 * @brief 更新超级电容信息
 * @param[in] cup 超级电容实例指针
 */
void updateSuperCupInfo(SuperCup_Instance_s *cup);

#endif /* SUPER_CUP_H */
