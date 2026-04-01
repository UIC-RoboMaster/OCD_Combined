#ifndef COMM_TASK_H
#define COMM_TASK_H

#include "motor.h"

typedef enum
{
    GIMBAL_DISABLE = 0x00,
    GIMBAL_CONSTANT = 0x01,
    GIMBAL_LOCKDOWN = 0x02,
    GIMBAL_SNIPER = 0x03,
    GIMBAL_AUTOAIM = 0x04,
} Gimbal_State_e;

typedef enum
{
    TRIGGER_DISABLE = 0x00,
    TRIGGER_LOCKDOWN = 0x01,
    TRIGGER_ENABLE = 0x02,
} Trigger_State_e;

typedef struct
{
    struct
    {
        uint32_t StdId;
        DJI_Motor_Info_Typedef yaw;
        DJI_Motor_Info_Typedef trigger;
        int16_t rxbuf[4];
        uint8_t init_request;
        uint8_t is_use_supercap;
        uint8_t disable_cap_complate;
        uint8_t is_reset_ui;
        Gimbal_State_e gimbal_state;
        bool trigger_reload;
        uint8_t is_autoaim_locked;
        uint8_t is_gimbal_locked;
        uint8_t gunpowder_index;
        uint8_t camera_state;
        bool is_spin_reverse;

        float pitch_angle;

        struct
        {
            uint32_t cnt;
            uint32_t last_time;
        } check_comm_timeout;
    } from_gimbal;

    struct
    {
        uint8_t init_complate;
        uint8_t init_trigger_cnt;
        uint8_t is_dead;
        uint8_t is_overheat;
    } to_gimbal;
    struct
    {
        uint8_t CAN2_200[8];
        uint8_t CAN1_310[8];
        uint8_t CAN1_211[8];
        uint8_t CAN2_1FF[8];
    } txbuf;

} comm_info_typedef;

extern comm_info_typedef comm;

#endif // COMM_TASK_H
