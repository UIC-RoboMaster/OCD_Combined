#ifndef MOTION_TASK_H
#define MOTION_TASK_H

#include "motor.h"
#include "Power_Ctrl.h"

typedef enum
{
    LF,
    LB,
    RB,
    RF,
} chassis_pid_para_typedef_e;

typedef enum
{
    CHASSIS_DISABLE = 0x00,
    CHASSIS_LOCKDOWN = 0x01,
    CHASSIS_FOLLOW = 0x02,
    CHASSIS_SPIN = 0x03,
} Chassis_State_e;

typedef struct
{
    struct
    {
        DJI_Motor_Info_Typedef LF;
        DJI_Motor_Info_Typedef LB;
        DJI_Motor_Info_Typedef RB;
        DJI_Motor_Info_Typedef RF;

        DJI_Motor_Info_Typedef thrust_L;
        DJI_Motor_Info_Typedef thrust_R;
    } motor;

    struct
    {
        Motor_CtrlInfo_Typedef LF;
        Motor_CtrlInfo_Typedef LB;
        Motor_CtrlInfo_Typedef RB;
        Motor_CtrlInfo_Typedef RF;

        Motor_CtrlInfo_Typedef thrust_pid_L;
        Motor_CtrlInfo_Typedef thrust_pid_R;

        Motor_CtrlInfo_Typedef follow_pid;
        Motor_CtrlInfo_Typedef spinning_pid;
        Motor_CtrlInfo_Typedef spinning_pid_reverse;
        Motor_CtrlInfo_Typedef Lockdown_pid_LF;
        Motor_CtrlInfo_Typedef Lockdown_pid_LB;
        Motor_CtrlInfo_Typedef Lockdown_pid_RB;
        Motor_CtrlInfo_Typedef Lockdown_pid_RF;
    } pid;

    struct
    {
        float Vx;
        float Vy;
        float Vw;

        float pre_Vx;
        float pre_Vy;

        float pre1_Vx;
        float pre1_Vy;

        float rate_coef;
    } coord;

    struct
    {
        int16_t LF;
        int16_t LB;
        int16_t RB;
        int16_t RF;
    } solving;

    struct
    {
        float yaw_offset_360;
        float yaw_offset_180;
        float yaw_offset_forward;
        float transfrom_sin;
        float transfrom_cos;
        float spinning_speed;
        float K_spin;
        float v_thrust;
        float feedforward[4];

        float lockdown_LF;
        float lockdown_LB;
        float lockdown_RB;
        float lockdown_RF;

        bool is_lockdown;
        float lockdown_time;

        float total_energy;
        float total_energy_percent;

    } extra_func;

    Chassis_State_e state;

} chassis_info_typedef;

typedef struct
{
    float chassis_pitch;
    float cg_y1;

    float L_lb;
    float L_rb;
    float L_lf;
    float L_rf;

    float k_lb;
    float k_rb;
    float k_lf;
    float k_rf;

    float I_lb;
    float I_rb;
    float I_lf;
    float I_rf;

} Chassis_Pitch_Feedforward_s;

typedef struct
{
    float chassis_power_measure;
    uint8_t cap_percent;
    bool is_update;
    uint8_t power_out_flag;
    float total_power;
} super_cap_s;

extern super_cap_s super_cap;
extern chassis_info_typedef chassis;
extern PowerCtrl_Typedef PowerCtrl_Info;

extern float transBufferEnergy(uint16_t buffer_energy);

#endif // MOTION_TASK_H
