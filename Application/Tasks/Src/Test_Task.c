#include "Test_Task.h"
#include "bsp_buzzer.h"
#include "bsp_can.h"
#include "super_cup.h"
#include "motor.h"
#include "referee_system.h"
#include "remote_control.h"
#include "INS_Task.h"
#include "minipc.h"

static void motor_init(void);
static void motor_ctrl(void);

DM_Motor_Instance_s *test_motor;

void Test_Task(void const *argument)
{
    /* USER CODE BEGIN Test_Task */
    motor_init();
    /* Infinite loop */
    for (;;)
    {
        motor_ctrl();
        // ItsMyGo();
    }
    /* USER CODE END Test_Task */
}

static void motor_init(void)
{
    DM_Motor_Init_Config_s test_motor_config = {
        .motor_type = DM_J4310,
        .can_config = {
            .hcan = &hcan1,
            .tx_id = 0x01,
            .rx_id = 0x00,
        },
        .control_config = {
            .closedloop_type = VELOCITY_LOOP | ANGLE_LOOP,
            .velocity_feedback_type = ENCODER,
            .angle_feedback_type = ENCODER,
            .controller_para = {
                .velocity = {10, 0, 0, 0, 0, 10000, 0, 0, 0, 0},
                .angle = {10, 0, 0, 0, 0, 5000, 0, 0, 0, 0},
                .improve_velocity = IMPROVE_NONE,
                .improve_angle = IMPROVE_NONE,
            },
        },
    };

    test_motor = initDMMotor(&test_motor_config);
    setDMMotorMode(test_motor, DM_START);
}

static void motor_ctrl(void)
{
    setDMMotorRef(test_motor, 20);
    controlDMMotor();
    //    uint32_t time, last_time = 0;
    //    time = HAL_GetTick() * 0.001;
    //    if (time - last_time > 10)
    //    {
    //        last_time = time;
    //        setDMMotorMode(test_motor, DM_Disable);
    //    }
}

// static void FireControl(Fire_Control_Instance_s *fc, DJI_Motor_Instance_s *trigger, int16_t remote_input)
// {
//     if (Referee_Info.power_heat_data.shooter_42mm_barrel_heat > 500)
//         fc->state = FIRE_STATE_OVERHEAT;
//     else
//         fc->state = FIRE_STATE_READY;

//     if (remote_input >= REMOTE_THRESHOLD_HIGH && fc->state == FIRE_STATE_READY)
//     {
//         fc->state = FIRE_STATE_RELOAD;
//         fc->target_angle -= TRIGGER_ANGLE_STEP;
//         fc->reload_time = HAL_GetTick() * 1e-3;
//         fc->stuct_time = HAL_GetTick() * 1e-3;
//     }
//     else if (remote_input == 0 &&
//              (HAL_GetTick() - fc->reload_time) > RELOAD_TIMEOUT)
//     {
//         fc->state = FIRE_STATE_READY;
//     }

//     if (fc->state != FIRE_STATE_STUCK && trigger->measure.current <= -TRIGGER_STUCK_CURRENT && HAL_GetTick() - fc->stuct_time > STUCK_TIMEOUT)
//     {
//         fc->state = FIRE_STATE_STUCK;
//         fc->target_angle += TRIGGER_ANGLE_STEP;
//     }
//     else if ((fc->state == FIRE_STATE_STUCK) && (trigger->measure.current >= -TRIGGER_STUCK_CURRENT - 1000) &&
//              (HAL_GetTick() - fc->stuct_time) > STUCK_TIMEOUT * 2)
//     {
//         fc->state = FIRE_STATE_READY;
//     }
// }
