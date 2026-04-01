#include "Attack_Task.h"
#include "HeartBeat_Task.h"
#include "motor.h"

DJI_Motor_Instance_s *gunpowder_L;
DJI_Motor_Instance_s *gunpowder_R;
DJI_Motor_Instance_s *gunpowder_Up;
DJI_Motor_Instance_s *trigger;

void startAttackSystem(Fire_Control_Output_s *fire_control)
{
    setDJIMotorEnableFlag(gunpowder_L, DJI_ENABLE);
    setDJIMotorEnableFlag(gunpowder_R, DJI_ENABLE);
    setDJIMotorEnableFlag(gunpowder_Up, DJI_ENABLE);
    setDJIMotorRef(gunpowder_L, fire_control->target_speed);
    setDJIMotorRef(gunpowder_R, fire_control->target_speed);
    setDJIMotorRef(gunpowder_Up, fire_control->target_speed);
    setDJIMotorEnableFlag(trigger, fire_control->trigger_enable_flag);
    setDJIMotorRef(trigger, fire_control->target_angle);
}
