#include "Motion_Task.h"
#include "COMM_Task.h"
#include "INS_Task.h"
#include "remote_control.h"
#include "arm_math.h"
#include "ramp.h"
#include "Power_Ctrl.h"
#include "referee_system.h"
#include "bsp_dwt.h"

static float NormalizeAngleTo180(float angle);
static void TaskInit(void);
static void MotionON(void);
static void MotionOFF(void);
static void openThrust(void);
static void closeThrust(void);
static bool getThrustFlag(void);
static void getChassisFeedforward(Chassis_Pitch_Feedforward_s *feedforward);

chassis_info_typedef chassis;
PowerCtrl_Typedef PowerCtrl_Info;
super_cap_s super_cap;
PID_Info_TypeDef power_pid;
Motor_CtrlInfo_Typedef *pid_ptr[4];
DJI_Motor_Info_Typedef *motor_ptr[4];
Chassis_Pitch_Feedforward_s chassis_feedforward;

#define FORWARD_ZERO_OFFSET -128.979492f
#define ENCODER_2_ANGLE 0.0439453125f

#define WHEEL_BASE 442.20f           // 纵向轴距(前进后退方向，单位mm)
#define TRACK_WIDTH 418.77f          // 横向轮距(左右平移方向，单位mm)
#define RADIUS_WHEEL 75.60f          // 轮子半径(单位mm)
#define CG_X0 212.66f                // 重心距左后轮X方向偏移(左右平移方向)
#define CG_Y0 218.42f                // 重心距左后轮Y方向偏移(前进后退方向)
#define CG_Z0 117.72f                // 重心距左后轮Z方向偏移(垂直方向)
#define TOTAL_WEIGHT 284             // 整车重(单位N，约29kg)
#define CHASSIS_HORIZON_ANGLE -1.20f // 底盘水平时陀螺仪pitch数据(校准用)

void Motion_Task(void const *argument)
{
    /* USER CODE BEGIN Motion_Task */
    TaskInit();
    /* Infinite loop */
    for (;;)
    {
        if ((chassis.state == CHASSIS_LOCKDOWN || chassis.state == CHASSIS_SPIN || chassis.state == CHASSIS_FOLLOW))
        {
            MotionON();

            // if (getThrustFlag())
            // {
            //     openThrust();
            // }
            // else
            // {
            //     closeThrust();
            // }
        }
        else if (chassis.state == CHASSIS_DISABLE || Referee_System_Info.robot_status.mains_power_chassis_output == 0)
        {
            MotionOFF();
            // closeThrust();
        }

        osDelay(1);
    }
    /* USER CODE END Motion_Task */
}

float normal_pid_para[][10] = {
    [LF] = {12, 0.05, 0, 0, 3000, 14000, 0, 0, 0, 0},
    [LB] = {12, 0, 0, 0, 0, 16000, 0, 0, 0, 0},
    [RB] = {12, 0, 0, 0, 0, 16000, 0, 0, 0, 0},
    [RF] = {12, 0, 0, 0, 0, 16000, 0, 0, 0, 0},
};

float follow_pid_para[][10] = {
    [0] = {6, 0, 0, 0, 0, 2500, 0, 0, 0, 0},
    [1] = {10, 0, 0, 0, 1000, 10000, 0, 0, 0, 0},
};

float spinning_pid_para[][10] = {
    [0] = {8, 0.15, 0, 0, 4000, 14000, 0, 0, 0, 0},
    // [0] = {40, 0.15, 0, 0, 4000, 14000, 0, 0, 0, 0},
};

float lockdown_pid_para[][10] = {
    [0] = {45, 0, 0, 0, 0, 4000, 0, 0, 0, 0},
    [1] = {15, 0, 0, 0, 0, 14000, 0, 0, 0, 0},

};

float pid_power_para[10] = {2, 0, 0, 0, 0, 120, 0, 0, 0, 0};
float power_ctrl_para[5] = {0.15f, 5.25e-7, 3, 0.0001f, 1000};
// float power_ctrl_para[5] = {1.457e-7, 1.23e-7, 3, 0.0001, 2000};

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

/**
 * @brief 将能量缓冲值转换为百分比
 * @param buffer_energy 能量缓冲值 (uint16_t)
 * @return 返回百分比值 (0.0 ~ 1.0)
 */
float transBufferEnergy(uint16_t buffer_energy)
{
    // 定义阈值
    const uint16_t MIN_THRESHOLD = 0;  // 最小阈值，低于此值返回0%
    const uint16_t MAX_THRESHOLD = 20; // 最大阈值，高于此值返回100%

    // 边界条件判断
    if (buffer_energy >= MAX_THRESHOLD)
    {
        return 1.0f; // 100%
    }
    else if (buffer_energy <= MIN_THRESHOLD)
    {
        return 0.0f; // 0%
    }

    // 线性插值计算百分比
    // 公式: percentage = (buffer_energy - MIN) / (MAX - MIN)
    float percentage = (float)(buffer_energy - MIN_THRESHOLD) / (float)(MAX_THRESHOLD - MIN_THRESHOLD);

    return percentage; // 返回 0.0 到 1.0 之间的值
}

/**
 * @brief 根据等级获取功率增益
 * @param is_enabled 功能启用标志位
 * @return 返回根据等级计算的功率增益系数
 */
float getPowerLevelGain(uint8_t is_enabled)
{
    // if (comm.from_gimbal.disable_cap_complate == 1)
    // {
    //     comm.to_gimbal.disable_	cap_request = 0;
    // }

    // 获取等级
    uint8_t robot_level = Referee_System_Info.robot_status.robot_level;

    // 根据等级返回不同的增益系数
    if (is_enabled && super_cap.cap_percent > 30)
    {
        switch (robot_level)
        {
        case 1:
            return 45; // 1级

        case 2:
            return 45; // 2级

        case 3:
            return 45; // 3级

        case 4:
            return 45; // 4级

        case 5:
            return 35; // 5级

        case 6:
            return 35; // 6级

        case 7:
            return 25; // 7级

        case 8:
            return 25; // 8级

        case 9:
            return 25; // 9级

        case 10:
            return 25; // 10级

        default:
            return 0;
        }
    }
    else
    {
        return 0;
    }
}

void TaskInit(void)
{
    PID_Init(&power_pid, PID_POSITION, pid_power_para, IMPROVE_NONE);

    PowerCtrl_Init(&PowerCtrl_Info, MECANUM_CHASSIS, 0.99999f, 1e-5, power_ctrl_para);
    //    PowerCtrl_Init(&PowerCtrl_Info, MACUNUM, 0.99997f, 1e-4, power_ctrl_para);
    // EXPLAIN: initialize the PID parameters, the PID calculation method, and the PID improvement method.
    MotorCtrlInit(&chassis.pid.LF, normal_pid_para[LF], 0, NONE, IMPROVE_NONE);
    MotorCtrlInit(&chassis.pid.LB, normal_pid_para[LF], 0, NONE, IMPROVE_NONE);
    MotorCtrlInit(&chassis.pid.RB, normal_pid_para[LF], 0, NONE, IMPROVE_NONE);
    MotorCtrlInit(&chassis.pid.RF, normal_pid_para[LF], 0, NONE, IMPROVE_NONE);

    MotorCtrlInit(&chassis.pid.follow_pid, follow_pid_para[0], follow_pid_para[1], Cascade, IMPROVE_NONE);
    MotorCtrlInit(&chassis.pid.spinning_pid, spinning_pid_para[0], 0, NONE, IMPROVE_NONE);
    MotorCtrlInit(&chassis.pid.spinning_pid_reverse, spinning_pid_para[0], 0, NONE, IMPROVE_NONE);

    MotorCtrlInit(&chassis.pid.Lockdown_pid_LF, lockdown_pid_para[0], lockdown_pid_para[1], Cascade, IMPROVE_NONE);
    MotorCtrlInit(&chassis.pid.Lockdown_pid_LB, lockdown_pid_para[0], lockdown_pid_para[1], Cascade, IMPROVE_NONE);
    MotorCtrlInit(&chassis.pid.Lockdown_pid_RB, lockdown_pid_para[0], lockdown_pid_para[1], Cascade, IMPROVE_NONE);
    MotorCtrlInit(&chassis.pid.Lockdown_pid_RF, lockdown_pid_para[0], lockdown_pid_para[1], Cascade, IMPROVE_NONE);

    MotorCtrlInit(&chassis.pid.thrust_pid_L, normal_pid_para[LF], 0, NONE, IMPROVE_NONE);
    MotorCtrlInit(&chassis.pid.thrust_pid_R, normal_pid_para[LF], 0, NONE, IMPROVE_NONE);

    chassis.extra_func.spinning_speed = 500;

    chassis.extra_func.K_spin = -0.001f;

    chassis.extra_func.v_thrust = 2000;

    chassis.coord.rate_coef = 10;
}

void MotionON(void)
{
    getChassisFeedforward(&chassis_feedforward);

    if ((chassis.coord.pre_Vx == 0 && chassis.coord.pre_Vy == 0) &&
        (chassis.state == CHASSIS_LOCKDOWN))
    {
        if (chassis.extra_func.lockdown_time == 0)
        {
            chassis.extra_func.lockdown_time = HAL_GetTick() * 1e-3;
        }
        else if (((HAL_GetTick() * 1e-3) - chassis.extra_func.lockdown_time) > 3)
        {
            chassis.extra_func.is_lockdown = true;
        }
        else
        {
            chassis.extra_func.is_lockdown = false;
        }
    }
    else
    {
        chassis.extra_func.is_lockdown = false;
        if ((((HAL_GetTick() * 1e-3) - chassis.extra_func.lockdown_time) > 1) && (chassis.extra_func.is_lockdown == false))
        {
            chassis.extra_func.lockdown_time = 0;
        }
    }

    // EXPLAIN: the angle between the chassis coordinate system and the gimbal coordinate system.
    chassis.extra_func.yaw_offset_360 = comm.from_gimbal.yaw.Data.angle - FORWARD_ZERO_OFFSET;
    chassis.extra_func.yaw_offset_180 = NormalizeAngleTo180(chassis.extra_func.yaw_offset_360);
    chassis.extra_func.yaw_offset_forward = NormalizeAngleTo180(chassis.extra_func.yaw_offset_360);

    // chassis.coord.pre_Vx = f_Ramp_Calc(chassis.coord.pre_Vx, chassis.coord.pre1_Vx, 1.2);
    // chassis.coord.pre_Vy = f_Ramp_Calc(chassis.coord.pre_Vy, chassis.coord.pre1_Vy, 1.2);

    if (chassis.extra_func.is_lockdown)
    {
        MotorCtrl(true, &chassis.pid.Lockdown_pid_LF, chassis.extra_func.lockdown_LF, chassis.motor.LF.Data.angle, chassis.motor.LF.Data.velocity, 0);
        MotorCtrl(true, &chassis.pid.Lockdown_pid_LB, chassis.extra_func.lockdown_LB, chassis.motor.LB.Data.angle, chassis.motor.LB.Data.velocity, 0);
        MotorCtrl(true, &chassis.pid.Lockdown_pid_RB, chassis.extra_func.lockdown_RB, chassis.motor.RB.Data.angle, chassis.motor.RB.Data.velocity, 0);
        MotorCtrl(true, &chassis.pid.Lockdown_pid_RF, chassis.extra_func.lockdown_RF, chassis.motor.RF.Data.angle, chassis.motor.RF.Data.velocity, 0);
    }
    else
    {
        if (chassis.state == CHASSIS_FOLLOW || chassis.state == CHASSIS_LOCKDOWN)
        {
            if (chassis.extra_func.yaw_offset_forward > 90.f)
            {
                chassis.extra_func.yaw_offset_forward -= 180.f;
            }
            else if (chassis.extra_func.yaw_offset_forward < -90.f)
            {
                chassis.extra_func.yaw_offset_forward += 180.f;
            }

            chassis.extra_func.transfrom_sin = arm_sin_f32(chassis.extra_func.yaw_offset_180 * DegreesToRadians);
            chassis.extra_func.transfrom_cos = arm_cos_f32(chassis.extra_func.yaw_offset_180 * DegreesToRadians);
            chassis.coord.Vx = ((chassis.coord.pre_Vx * chassis.extra_func.transfrom_cos) - (chassis.coord.pre_Vy * chassis.extra_func.transfrom_sin)) * chassis.coord.rate_coef;
            chassis.coord.Vy = ((chassis.coord.pre_Vx * chassis.extra_func.transfrom_sin) + (chassis.coord.pre_Vy * chassis.extra_func.transfrom_cos)) * chassis.coord.rate_coef;

            chassis.solving.LF = (chassis.coord.Vx + chassis.coord.Vy + chassis.coord.Vw);
            chassis.solving.LB = (-chassis.coord.Vx + chassis.coord.Vy + chassis.coord.Vw);
            chassis.solving.RB = (-chassis.coord.Vx - chassis.coord.Vy + chassis.coord.Vw);
            chassis.solving.RF = (chassis.coord.Vx - chassis.coord.Vy + chassis.coord.Vw);

            MotorCtrl(true, &chassis.pid.LF, chassis.solving.LF, chassis.motor.LF.Data.velocity, 0, chassis.extra_func.feedforward[LF]);
            MotorCtrl(true, &chassis.pid.LB, chassis.solving.LB, chassis.motor.LB.Data.velocity, 0, chassis.extra_func.feedforward[LB]);
            MotorCtrl(true, &chassis.pid.RB, chassis.solving.RB, chassis.motor.RB.Data.velocity, 0, chassis.extra_func.feedforward[RB]);
            MotorCtrl(true, &chassis.pid.RF, chassis.solving.RF, chassis.motor.RF.Data.velocity, 0, chassis.extra_func.feedforward[RF]);

            if (chassis.state == CHASSIS_LOCKDOWN)
            {
                MotorCtrl(true, &chassis.pid.follow_pid, 90, chassis.extra_func.yaw_offset_180, INS_Info.yaw_gyro, 0);
            }
            else
            {
                MotorCtrl(true, &chassis.pid.follow_pid, 0, chassis.extra_func.yaw_offset_forward, INS_Info.yaw_gyro, 0);
            }

            chassis.coord.Vw = chassis.pid.follow_pid.Output;

            chassis.extra_func.lockdown_LF = chassis.motor.LF.Data.angle;
            chassis.extra_func.lockdown_LB = chassis.motor.LB.Data.angle;
            chassis.extra_func.lockdown_RB = chassis.motor.RB.Data.angle;
            chassis.extra_func.lockdown_RF = chassis.motor.RF.Data.angle;
        }

        // EXPLAIN: use rotation matrix map the gimbal coordinate system to the chassis coordinate system.
        if (chassis.state == CHASSIS_SPIN)
        {
            chassis.extra_func.transfrom_sin = arm_sin_f32((chassis.extra_func.yaw_offset_180 * DegreesToRadians) + (chassis.extra_func.K_spin * INS_Info.yaw_gyro));
            chassis.extra_func.transfrom_cos = arm_cos_f32((chassis.extra_func.yaw_offset_180 * DegreesToRadians) + (chassis.extra_func.K_spin * INS_Info.yaw_gyro));
            chassis.coord.Vx = ((chassis.coord.pre_Vx * chassis.extra_func.transfrom_cos) - (chassis.coord.pre_Vy * chassis.extra_func.transfrom_sin)) * chassis.coord.rate_coef;
            chassis.coord.Vy = ((chassis.coord.pre_Vx * chassis.extra_func.transfrom_sin) + (chassis.coord.pre_Vy * chassis.extra_func.transfrom_cos)) * chassis.coord.rate_coef;

            if (comm.from_gimbal.is_spin_reverse)
            {
                MotorCtrl(true, &chassis.pid.spinning_pid_reverse, -chassis.extra_func.spinning_speed, INS_Info.yaw_gyro, 0, 0);
                chassis.coord.Vw = -chassis.pid.spinning_pid_reverse.Output;
            }
            else
            {
                MotorCtrl(true, &chassis.pid.spinning_pid, chassis.extra_func.spinning_speed, INS_Info.yaw_gyro, 0, 0);
                chassis.coord.Vw = -chassis.pid.spinning_pid.Output;
            }

            // EXPLAIN: the mecanum wheel target speed calculation.
            chassis.solving.LF = (chassis.coord.Vx + chassis.coord.Vy + chassis.coord.Vw);
            chassis.solving.LB = (-chassis.coord.Vx + chassis.coord.Vy + chassis.coord.Vw);
            chassis.solving.RB = (-chassis.coord.Vx - chassis.coord.Vy + chassis.coord.Vw);
            chassis.solving.RF = (chassis.coord.Vx - chassis.coord.Vy + chassis.coord.Vw);

            // EXPLAIN: the PID calculation.
            MotorCtrl(true, &chassis.pid.LF, chassis.solving.LF, chassis.motor.LF.Data.velocity, 0, chassis.extra_func.feedforward[LF]);
            MotorCtrl(true, &chassis.pid.LB, chassis.solving.LB, chassis.motor.LB.Data.velocity, 0, chassis.extra_func.feedforward[LB]);
            MotorCtrl(true, &chassis.pid.RB, chassis.solving.RB, chassis.motor.RB.Data.velocity, 0, chassis.extra_func.feedforward[RB]);
            MotorCtrl(true, &chassis.pid.RF, chassis.solving.RF, chassis.motor.RF.Data.velocity, 0, chassis.extra_func.feedforward[RF]);
        }
    }

    pid_ptr[0] = &chassis.pid.LF;
    pid_ptr[1] = &chassis.pid.LB;
    pid_ptr[2] = &chassis.pid.RB;
    pid_ptr[3] = &chassis.pid.RF;
    motor_ptr[0] = &chassis.motor.LF;
    motor_ptr[1] = &chassis.motor.LB;
    motor_ptr[2] = &chassis.motor.RB;
    motor_ptr[3] = &chassis.motor.RF;

    f_PID_Calculate(&power_pid, 60, Referee_System_Info.power_heat_data.buffer_energy);

    if (super_cap.power_out_flag == 1)
    {
        PowerCtrl_Info.Power_Max = Referee_System_Info.robot_status.chassis_power_limit + getPowerLevelGain(super_cap.power_out_flag);
    }
    else
    {
        PowerCtrl_Info.Power_Max = Referee_System_Info.robot_status.chassis_power_limit - power_pid.Output;
    }

    PowerCtrl(&PowerCtrl_Info, pid_ptr, motor_ptr);
}

void MotionOFF(void)
{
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

void openThrust(void)
{
    MotorCtrl(true, &chassis.pid.thrust_pid_L, chassis.extra_func.v_thrust, chassis.motor.thrust_L.Data.velocity, 0, 0);
    MotorCtrl(true, &chassis.pid.thrust_pid_R, chassis.extra_func.v_thrust, chassis.motor.thrust_R.Data.velocity, 0, 0);
}

void closeThrust(void)
{
    MotorCtrl(false, &chassis.pid.thrust_pid_L, 0, 0, 0, 0);
    MotorCtrl(false, &chassis.pid.thrust_pid_R, 0, 0, 0, 0);
}

bool getThrustFlag(void)
{
    if (INS_Info.pit_angle > 15.f || INS_Info.pit_angle < -15.f)
    {
        return true;
    }
    else
    {
        return false;
    }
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

static void getChassisFeedforward(Chassis_Pitch_Feedforward_s *feedforward)
{
    // 1. 获取当前底盘俯仰角并转换为弧度
    feedforward->chassis_pitch = -(INS_Info.pit_angle - CHASSIS_HORIZON_ANGLE) * DegreesToRadians;

    // 2. 计算重心投影点的Y坐标
    feedforward->cg_y1 = CG_Y0 - CG_Z0 * tanf(feedforward->chassis_pitch);

    // 限制cg_y1在0到WHEEL_BASE之间，防止超出轴距范围
    Limit_Value(&feedforward->cg_y1, 0, WHEEL_BASE);

    // 3. 计算各轮到重心投影点的距离
    // 左后轮距离
    feedforward->L_lb = sqrtf(CG_X0 * CG_X0 + feedforward->cg_y1 * feedforward->cg_y1);
    // 右后轮距离
    feedforward->L_rb = sqrtf((TRACK_WIDTH - CG_X0) * (TRACK_WIDTH - CG_X0) + feedforward->cg_y1 * feedforward->cg_y1);
    // 左前轮距离
    feedforward->L_lf = sqrtf(CG_X0 * CG_X0 + (WHEEL_BASE - feedforward->cg_y1) * (WHEEL_BASE - feedforward->cg_y1));
    // 右前轮距离
    feedforward->L_rf = sqrtf((TRACK_WIDTH - CG_X0) * (TRACK_WIDTH - CG_X0) + (WHEEL_BASE - feedforward->cg_y1) * (WHEEL_BASE - feedforward->cg_y1));

    // 4. 计算各轮的力分配系数β
    // 左后轮系数
    feedforward->k_lb = 1 / (1 + feedforward->L_lb / feedforward->L_rb + feedforward->L_lb / feedforward->L_lf + feedforward->L_lb / feedforward->L_rf);
    // 右后轮系数
    feedforward->k_rb = 1 / (1 + feedforward->L_rb / feedforward->L_lb + feedforward->L_rb / feedforward->L_lf + feedforward->L_rb / feedforward->L_rf);
    // 左前轮系数
    feedforward->k_lf = 1 / (1 + feedforward->L_lf / feedforward->L_lb + feedforward->L_lf / feedforward->L_rb + feedforward->L_lf / feedforward->L_rf);
    // 右前轮系数
    feedforward->k_rf = 1 / (1 + feedforward->L_rf / feedforward->L_lb + feedforward->L_rf / feedforward->L_rb + feedforward->L_rf / feedforward->L_lf);

    // 5. 计算各电机前馈电流值
    // 2730.6666f = 16384/20/0.3 (电调分辨率/最大电流/电机力矩常数)
    // 左后轮电流
    feedforward->I_lb = 2730.6666f * feedforward->k_lb * TOTAL_WEIGHT * RADIUS_WHEEL / 1000 * sinf(feedforward->chassis_pitch);
    // 右后轮电流
    feedforward->I_rb = 2730.6666f * feedforward->k_rb * TOTAL_WEIGHT * RADIUS_WHEEL / 1000 * sinf(feedforward->chassis_pitch);
    // 左前轮电流
    feedforward->I_lf = 2730.6666f * feedforward->k_lf * TOTAL_WEIGHT * RADIUS_WHEEL / 1000 * sinf(feedforward->chassis_pitch);
    // 右前轮电流
    feedforward->I_rf = 2730.6666f * feedforward->k_rf * TOTAL_WEIGHT * RADIUS_WHEEL / 1000 * sinf(feedforward->chassis_pitch);

    // 6. 将前馈电流值赋给电机控制结构体
    // 注意右侧电机方向相反，所以取负值
    chassis.extra_func.feedforward[0] = feedforward->I_lb;
    chassis.extra_func.feedforward[3] = -feedforward->I_rb;
    chassis.extra_func.feedforward[1] = feedforward->I_lf;
    chassis.extra_func.feedforward[2] = -feedforward->I_rf;
}
