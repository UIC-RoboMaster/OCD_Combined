/**
 * @file power_ctrl.h
 * @brief 功率控制器模块头文件
 * @author Chen Hongxiang (Original)
 * @author Gao Xing (Encapsulation)
 * @date 2025/2/12
 * @version v1.0
 */

#ifndef POWER_CTRL_H
#define POWER_CTRL_H

#include "rls.h"
#include "math.h"
#include "motor.h"

#define CURRENT_TO_TORQUE_RATIO (1.927e-5f)

/**
 * @brief 功率控制器实例结构体
 */
typedef struct
{
    Motor_PowerCtrl_Config_s param; /*!< 控制参数 */
    float power_max;                /*!< 最大功率限制 */
    float power_allin;              /*!< 总功率 */
    float power_limit[4];           /*!< 输出功率限制 */
    float menbership[4];            /*!< 隶属度 */
    float torque[4];                /*!< 输出力矩 */
    float err[4];                   /*!< PID误差 */
    float k;                        /*!< 分配因子 */

    /**
     * @brief 累加和数据结构体
     */
    struct
    {
        float torque2_sum; /*!< 力矩平方和 */
        float omiga2_sum;  /*!< 角速度平方和 */
        float power_sum;   /*!< 功率和 */
        float err_sum;     /*!< 误差和 */
    } sum;

    /**
     * @brief 电机输入数据结构体
     */
    struct
    {
        float power_in[4]; /*!< 单电机功率 */
        float torque[4];   /*!< 单电机力矩 */
        float omiga[4];    /*!< 单电机角速度 */
        float torque_2[4]; /*!< 单电机力矩平方 */
        float omiga_2[4];  /*!< 单电机角速度平方 */
    } target;

    float output[4]; /*!< 输出值 */
} PowerCtrl_Instance_s;

/**
 * @brief 初始化功率控制器实例
 * @param config 功率控制器参数配置
 * @return PowerCtrl_Instance_s* 功率控制器实例指针,失败返回NULL
 */
PowerCtrl_Instance_s *initPowerController(Motor_PowerCtrl_Config_s *config);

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
void startPowerCtrlMecanum(
    PowerCtrl_Instance_s *instance,
    DJI_Motor_Instance_s *motors[4]);

/**
 * @brief 启动舵轮底盘功率控制
 * @param instance 功率控制器实例
 * @param course_motors 转向电机实例数组
 * @param travel_motors 行进电机实例数组
 * @note 执行舵轮底盘的功率控制(待实现)
 * @todo 实现舵轮功率控制算法
 */
void startPowerCtrlSteer(
    PowerCtrl_Instance_s *instance,
    DJI_Motor_Instance_s *course_motors[4],
    DJI_Motor_Instance_s *travel_motors[4]);

#endif
