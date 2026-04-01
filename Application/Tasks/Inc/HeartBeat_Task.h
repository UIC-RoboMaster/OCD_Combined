#ifndef HEARTBEAT_TASK_H
#define HEARTBEAT_TASK_H

#include <stdint.h>
#include <stdbool.h>
#include "motor.h"

typedef enum
{
    SWITCH_UP = 0x01,
    SWITCH_MID = 0x03,
    SWITCH_DOWN = 0x02
} Switch_Position_e;

// 底盘系统状态
typedef enum
{
    CHASSIS_DISABLE = 0x00, // 失能模式
    CHASSIS_FOLLOW,         // 跟随模式
    CHASSIS_SPINNING,       // 小陀螺模式
    CHASSIS_LOCKDOWN,       // 锁定模式
} Chassis_State_e;

// 云台系统状态
typedef enum
{
    GIMBAL_DISABLE = 0x00, // 失能模式
    GIMBAL_CONSTANT,       // 恒定模式
    GIMBAL_SNIPER,         // 狙击模式
    GIMBAL_AUTOAIM,        // 自瞄模式
} Gimbal_State_e;

typedef enum
{
    GIMBAL_SUB_NONE = 0x00,    // 无子模式
    GIMBAL_SUB_LOCKDOWN = 0x02 // 锁定模式
} Gimbal_Sub_State_e;

// 发射系统状态
typedef enum
{
    FIRING_OFFLINE = 0x00, // 离线状态
    FIRING_ONLINE          // 在线状态
} Firing_State_e;

// 系统完整状态
typedef struct
{
    Chassis_State_e chassis_state;
    Gimbal_State_e gimbal_state;
    Gimbal_Sub_State_e gimbal_sub_state;
    Firing_State_e firing_state;
} System_State_s;

// 状态转换表项
typedef struct
{
    uint8_t s1;
    uint8_t s0;
    System_State_s next_state;
} State_Transition_s;

// 子模式状态转换表
typedef struct
{
    Gimbal_State_e parent_state;       // 云台状态
    Gimbal_Sub_State_e next_sub_state; // 下一个子状态
} Gimbal_Sub_Trans_s;

/**
 * @brief 射击状态枚举
 */
typedef enum
{
    FIRE_STATE_IDLE = 0x00,            // 空闲状态
    FIRE_STATE_READY = 0x01,           // 准备射击
    FIRE_STATE_RELOAD = 0x02,          // 正在重装填
    FIRE_STATE_TRIGGER_STUCK = 0x03,   // 拨弹盘卡停状态
    FIRE_STATE_GUNPOWDER_STUCK = 0x03, // 摩擦轮卡停状态
    FIRE_STATE_OVERHEAT = 0x04,        // 过热状态
    FIRE_STATE_BURST = 0x05,           // 爆发状态
} Fire_State_e;

/**
 * @brief 射击状态转换枚举
 */
typedef enum
{
    FIRE_TRANSITION_NONE = 0x00,               // 无转换
    FIRE_TRANSITION_TO_IDLE = 0x01,            // 转换到空闲
    FIRE_TRANSITION_TO_READY = 0x02,           // 转换到准备射击
    FIRE_TRANSITION_TO_RELOAD = 0x03,          // 转换到重装填
    FIRE_TRANSITION_TO_TRIGGER_STUCK = 0x04,   // 转换到拨弹盘卡停
    FIRE_TRANSITION_TO_GUNPOWDER_STUCK = 0x05, // 转换到摩擦轮卡停
    FIRE_TRANSITION_TO_OVERHEAT = 0x06,        // 转换到过热
    FIRE_TRANSITION_TO_CHANGE_SPEED = 0x07,    // 转换到改变射速

} Fire_State_Transition_e;

/**
 * @brief 射击控制输入结构体
 */
typedef struct
{
    Firing_State_e parent_state; // 发射系统父状态
    float current_time;          // 当前时间
    float reload_time;           // 重装填时间
    float stuck_time;            // 卡弹时间
    float barrel_heat;           // 枪管热量
    float trigger_current;       // 拨弹盘电流
    float gunpowder_current;     // 摩擦轮电流
    bool is_trigger_pressed;     // 扳机是否扣动
    bool is_change_speed;        // 是否改变射速
} Fire_Control_Input_s;

/**
 * @brief 射击控制输出结构体
 */
typedef struct
{
    Fire_State_e state;          // 当前状态
    float target_angle;          // 目标角度
    float target_speed;          // 目标速度
    uint8_t speed_level;         // 射速档位
    float explosive_payload[11]; // 装药量（射速）
    DJI_Motor_Enable_Flag_e trigger_enable_flag;
} Fire_Control_Output_s;

typedef struct
{
    float bullet_speed;
    float barrel_heat;
    uint8_t cup_capacity;
    uint8_t cap_max_power;
} B2B_Rev_s;

typedef struct
{
    int16_t Vx;
    int16_t Vy;
    uint8_t chassis_state;
} B2B_Send_s;

extern System_State_s main_state;

extern Fire_Control_Output_s fire_control;

#endif // !HEARTBEAT_TASK_H
