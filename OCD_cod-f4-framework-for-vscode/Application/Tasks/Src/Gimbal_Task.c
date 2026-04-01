#include "Gimbal_Task.h"
#include "HeartBeat_Task.h"
#include "INS_Task.h"
#include "remote_control.h"
#include "motor.h"
#include "minipc.h"

DM_Motor_Instance_s *pitch_motor;
DJI_Motor_Instance_s *yaw_motor;
DM_Motor_Instance_s *pitch_lock_motor;
DJI_Motor_Instance_s *yaw_lock_motor;
Remote_Control_Input_s rc_input;

float NormalizeAngleTo180(float angle)
{
    // 先处理360度周期
    angle = fmodf(angle, 360.0f);

    // 统一处理到[-180, 180)范围
    if (angle >= 180.0f)
        angle -= 360.0f;
    else if (angle < -180.0f)
        angle += 360.0f;

    return angle;
}

void LimitAngle(float *Input, float Max, float Min)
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

void startGimbal(System_State_s *state)
{
    if (state->gimbal_state == GIMBAL_DISABLE)
    {
        setDJIMotorEnableFlag(yaw_motor, DJI_DISABLE);
        setDMMotorMode(pitch_motor, DM_Disable);
    }
    if (state->gimbal_state == GIMBAL_CONSTANT || state->gimbal_state == GIMBAL_SNIPER)
    {
        if (state->gimbal_sub_state == GIMBAL_SUB_NONE)
        {
            float yaw_temp = 0.0f;
            float pitch_temp = 0.0f;

            if (state->gimbal_state == GIMBAL_CONSTANT)
            {
                yaw_temp -= remote_ctrl.rc.ch[0] * 0.00016f;
                pitch_temp -= remote_ctrl.rc.ch[1] * 0.00004f;
            }
            else if (state->gimbal_state == GIMBAL_SNIPER)
            {
                yaw_temp -= remote_ctrl.rc.ch[0] * 0.00004f;
                pitch_temp -= remote_ctrl.rc.ch[1] * 0.00001f;
            }

            LimitAngle(&pitch_temp, 10, -45);

            rc_input.yaw_ref = NormalizeAngleTo180(yaw_temp);
            rc_input.pitch_ref = pitch_temp;

            setDJIMotorEnableFlag(yaw_motor, DJI_ENABLE);
            setDJIMotorRef(yaw_motor, rc_input.yaw_ref);
            setDMMotorMode(pitch_motor, DM_START);
            setDMMotorRef(pitch_motor, rc_input.pitch_ref);

            rc_input.yaw_lock_ref = yaw_motor->measure.angle;
            rc_input.pitch_lock_ref = pitch_motor->measure.angle;
        }
        else if (state->gimbal_sub_state == GIMBAL_SUB_LOCKDOWN)
        {
            setDJIMotorEnableFlag(yaw_lock_motor, DJI_ENABLE);
            setDJIMotorRef(yaw_lock_motor, rc_input.yaw_lock_ref);
            setDMMotorMode(pitch_lock_motor, DM_START);
            setDMMotorRef(pitch_lock_motor, rc_input.pitch_lock_ref);

            // rc_input.yaw_ref = INS_Info.Yaw_Angle;
            // rc_input.pitch_ref = INS_Info.Pitch_Angle;
        }
    }
    if (state->gimbal_state == GIMBAL_AUTOAIM)
    {
        if (MiniPC_ReceivePacket.distance > 0)
        {
            rc_input.yaw_ref = MiniPC_ReceivePacket.yaw;
            rc_input.pitch_ref = MiniPC_ReceivePacket.pitch;

            setDJIMotorEnableFlag(yaw_motor, DJI_ENABLE);
            setDJIMotorRef(yaw_motor, rc_input.yaw_ref);
            setDMMotorMode(pitch_motor, DM_START);
            setDMMotorRef(pitch_motor, rc_input.pitch_ref);
        }
        else
        {
            rc_input.yaw_ref = INS_Info.Yaw_Angle;
            rc_input.pitch_ref = INS_Info.Pitch_Angle;

            setDJIMotorEnableFlag(yaw_motor, DJI_ENABLE);
            setDJIMotorRef(yaw_motor, rc_input.yaw_ref);
            setDMMotorMode(pitch_motor, DM_START);
            setDMMotorRef(pitch_motor, rc_input.pitch_ref);
        }
    }
}
