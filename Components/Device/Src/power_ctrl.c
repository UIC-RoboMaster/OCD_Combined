/**
 * @file power_ctrl.c
 * @brief 功率控制器模块封装实现
 * @author Chen Hongxiang (Original)
 * @author Gao Xing (Encapsulation)
 * @date 2025/2/12
 * @version v1.0
 *
 * @note
 * - 使用面向对象方式重构的功率控制器模块
 * - 基于DJI电机的底盘功率控制实现
 * - 支持麦轮和舵轮两种底盘类型
 * - 使用RLS算法进行功率预测
 * - 提供了统一的功率控制接口
 */

#include "power_ctrl.h"
#include "motor.h"
#include "super_cup.h"

extern SuperCup_Instance_s *super_cup_instance;

static RLS_Info_TypeDef RLS_PowerCtrl;

/**
 * @brief 初始化功率控制器实例
 * @param config 功率控制器参数配置
 * @return PowerCtrl_Instance_s* 功率控制器实例指针,失败返回NULL
 */
PowerCtrl_Instance_s *initPowerController(Motor_PowerCtrl_Config_s *config)
{
    PowerCtrl_Instance_s *instance = (PowerCtrl_Instance_s *)malloc(sizeof(PowerCtrl_Instance_s));
    if (instance == NULL)
        return NULL;
    memset(instance, 0, sizeof(PowerCtrl_Instance_s));

    instance->param = *config;

    if (config->chassis_type == MECANUM_CHASSIS)
    {
        RLS_Init(&RLS_PowerCtrl, 2, 1, config->lambda, config->p);
        RLS_PowerCtrl.Data.W[0] = config->k1;
        RLS_PowerCtrl.Data.W[1] = config->k2;
    }
    else if (config->chassis_type == STEER_CHASSIS)
    {
        RLS_Init(&RLS_PowerCtrl, 4, 1, config->lambda, config->p);
        RLS_PowerCtrl.Data.W[0] = config->k1;
        RLS_PowerCtrl.Data.W[1] = config->k2;
        RLS_PowerCtrl.Data.W[2] = config->k1;
        RLS_PowerCtrl.Data.W[3] = config->k2;
    }

    return instance;
}

/**
 * @brief 更新电机功率相关参数
 * @param instance 功率控制器实例
 * @param motor 电机实例数组,包含4个底盘电机
 * @note 计算每个电机的角速度、转矩、功率等参数
 */
static void updateMotorPower(PowerCtrl_Instance_s *instance, DJI_Motor_Instance_s *motor[4])
{
    const float k1 = instance->param.k1;
    const float k2 = instance->param.k2;

    for (uint8_t i = 0; i < 4; i++)
    {
        DJI_Motor_Measure_s *measure = &motor[i]->measure;
        float velocity = measure->velocity / 9.55f;
        float current = measure->current * CURRENT_TO_TORQUE_RATIO;

        float omiga = velocity;
        float torque = current;
        float omiga_2 = powf(omiga, 2.f);
        float torque_2 = powf(torque, 2.f);

        instance->target.omiga[i] = omiga;
        instance->target.torque[i] = torque;
        instance->target.omiga_2[i] = omiga_2;
        instance->target.torque_2[i] = torque_2;
        instance->target.power_in[i] = k1 * torque_2 + k2 * omiga_2 + omiga * torque;
        instance->err[i] = motor[i]->controller.pid_angle.Err[0];
    }
}

/**
 * @brief 计算总功率和相关参数
 * @param instance 功率控制器实例
 * @note 计算转矩平方和、角速度平方和、总功率,并进行功率限制
 */
static void calcSumPower(PowerCtrl_Instance_s *instance)
{
    instance->sum.torque2_sum = 0;
    instance->sum.omiga2_sum = 0;
    instance->sum.power_sum = instance->param.k3; // 加上固有功耗

    for (uint8_t i = 0; i < 4; i++)
    {
        instance->sum.torque2_sum += instance->target.torque_2[i];
        instance->sum.omiga2_sum += instance->target.omiga_2[i];
        instance->sum.power_sum += instance->target.power_in[i];
    }
    instance->power_allin = instance->sum.power_sum;
    VAL_LIMIT(instance->power_allin, -instance->power_max, instance->power_max); // TODO:已解决
}

/**
 * @brief 更新RLS算法参数
 * @param instance 功率控制器实例
 * @note 使用RLS算法更新k1、k2参数,用于功率预测模型
 */
static void updateRLSParams(PowerCtrl_Instance_s *instance)
{
    RLS_PowerCtrl.Data.X[0] = instance->sum.torque2_sum;
    RLS_PowerCtrl.Data.X[1] = instance->sum.omiga2_sum;
    RLS_PowerCtrl.Data.U[0] = instance->power_allin;
    if (super_cup_instance != NULL)
        RLS_PowerCtrl.Data.Y[0] = super_cup_instance->chassis_power_measure; // TODO
    else
        RLS_PowerCtrl.Data.Y[0] = 0;

    RLS_Update(&RLS_PowerCtrl);

    instance->param.k1 = RLS_PowerCtrl.Data.W[0];
    instance->param.k2 = RLS_PowerCtrl.Data.W[1];
}

/**
 * @brief 计算各电机功率限制
 * @param instance 功率控制器实例
 * @note 根据PID误差和功率分配计算每个电机的功率限制
 */
static void calcPowerLimit(PowerCtrl_Instance_s *instance)
{
    const float err_upper = instance->param.err_upper;
    const float err_lower = instance->param.err_lower;
    const float power_allin = instance->power_allin;

    // 计算误差和
    float err_sum = 0;
    for (uint8_t i = 0; i < 4; i++)
    {
        err_sum += fabsf(instance->err[i]);
    }
    instance->sum.err_sum = err_sum;

    // 计算分配因子K
    float k;
    if (err_sum > err_upper)
        k = 1;
    else if (err_sum < err_lower)
        k = 0;
    else
        k = (err_sum - err_lower) / (err_upper - err_lower);

    instance->k = k;

    const float power_sum = instance->sum.power_sum;

    for (uint8_t i = 0; i < 4; i++)
    {
        float err_ratio = (err_sum > 1e-6f) ? fabs(instance->err[i]) / err_sum : 0.25f;
        float power_ratio = (power_sum > 1e-6f) ? fabs(instance->target.power_in[i]) / power_sum : 0.25f;

        instance->menbership[i] = k * err_ratio + (1 - k) * power_ratio;
        instance->power_limit[i] = instance->menbership[i] * power_allin;
    }
}

/**
 * @brief 求解功率控制二次方程
 * @param instance 功率控制器实例
 * @param idx 电机索引
 * @param pid_output 当前PID输出
 * @return float 解得的输出值
 * @note 根据功率限制模型求解最优输出值
 */
static float solveQuadraticEquation(PowerCtrl_Instance_s *instance, uint8_t idx, float pid_output)
{
    const float k1 = instance->param.k1;
    const float k2 = instance->param.k2;
    const float k3 = instance->param.k3;

    const float omiga = instance->target.omiga[idx];
    const float omiga_2 = instance->target.omiga_2[idx];
    const float power_limit = instance->power_limit[idx];

    // 计算二次方程系数
    const float a = k1;
    const float b = omiga;
    const float c = omiga_2 * k2 + k3 * 0.25f - power_limit;

    // 计算判别式
    float delta = powf(b, 2.f) - 4 * a * c;

    // 处理判别式为NaN或Inf的情况
    if (isnan(delta) || isinf(delta))
    {
        delta = 0;
    }

    float torque;
    if (delta >= 0)
    {
        float sqrt_delta = sqrtf(delta);
        torque = pid_output >= 0 ? (-b + sqrt_delta) / (2 * a) : (-b - sqrt_delta) / (2 * a);
    }
    else
    {
        torque = -b / (2 * a);
    }

    instance->torque[idx] = torque;
    return torque / CURRENT_TO_TORQUE_RATIO;
}

/**
 * @brief 启动麦轮底盘功率控制
 * @param instance 功率控制器实例
 * @param motors 电机实例数组
 * @note 执行完整的功率控制流程:
 *       1. 更新电机功率参数
 *       2. 计算总功率
 *       3. 更新RLS参数
 *       4. 计算功率限制
 *       5. 更新电机输出
 */
static void updateMotorOutput(PowerCtrl_Instance_s *instance, DJI_Motor_Instance_s *motors[4])
{
    if (instance->sum.power_sum >= instance->power_max)
    {
        // 需要功率限制
        for (uint8_t i = 0; i < 4; i++)
        {
            Motor_Controller_Instance_s *controller = &motors[i]->controller;
            float pid_output = controller->pid_velocity.Output;

            instance->output[i] = solveQuadraticEquation(instance, i, pid_output);
        }
    }
    else
    {
        // 不需要功率限制,直接使用PID输出
        for (uint8_t i = 0; i < 4; i++)
        {
            Motor_Controller_Instance_s *controller = &motors[i]->controller;
            instance->output[i] = controller->pid_velocity.Output;
        }
    }
}

void startPowerCtrlMecanum(PowerCtrl_Instance_s *instance, DJI_Motor_Instance_s *motors[4])
{
    // 更新每个电机的功率信息

    updateMotorPower(instance, motors);

    // 计算总功率
    calcSumPower(instance);

    // 更新RLS参数
    updateRLSParams(instance);

    // 计算功率限制
    calcPowerLimit(instance);

    // 更新电机输出
    updateMotorOutput(instance, motors);
}

/**
 * @brief 启动舵轮底盘功率控制
 * @param instance 功率控制器实例
 * @param course_motors 转向电机实例数组
 * @param travel_motors 行进电机实例数组
 * @note 执行舵轮底盘的功率控制(待实现)
 * @todo 实现舵轮功率控制算法
 */
void startPowerCtrlSteer(PowerCtrl_Instance_s *instance,
                         DJI_Motor_Instance_s *course_motors[4],
                         DJI_Motor_Instance_s *travel_motors[4])
{
    // TODO: 实现舵轮功率控制
}
