/**
 * @file bsp_can.h
 * @brief CAN总线板级驱动包头文件
 * @details 实现了CAN总线的配置、发送和接收功能
 * @author Gao Xing
 * @date 2025/2/5
 * @version 1.0
 */

#ifndef BSP_CAN_H
#define BSP_CAN_H

#include "can.h"

/**
 * @brief CAN实例最大注册数量
 * @note 限制CAN实例的最大数量,防止内存溢出
 */
#define CAN_REGISTER_MAX_CNT 16

/**
 * @brief CAN过滤器最大数量
 * @note CAN1和CAN2各14个过滤器,共28个
 */
#define CAN_FILTER_MAX_CNT (2 * 14)

/**
 * @brief STM32 BXCAN控制器数量
 * @note F4系列有2个CAN控制器
 */
#define BXCAN_CNT 2

/**
 * @brief CAN实例结构体
 * @details 包含CAN通信所需的所有配置和数据
 */
#pragma pack(1)
 typedef struct can_instance
{
    CAN_HandleTypeDef *hcan;                    /*!< CAN句柄指针 */
    CAN_TxHeaderTypeDef tx_header;              /*!< CAN发送帧头 */
    uint32_t tx_id;                             /*!< CAN发送ID */
    uint32_t tx_mailbox;                        /*!< CAN发送邮箱 */
    uint8_t tx_data[8];                         /*!< CAN发送数据缓冲区 */
    uint32_t rx_id;                             /*!< CAN接收ID */
    uint8_t rx_data[8];                         /*!< CAN接收数据缓冲区 */
    uint8_t rx_len;                             /*!< CAN接收数据长度 */
    void (*onCANRevMsg)(struct can_instance *); /*!< CAN接收回调函数 */
    void *id;                                   /*!< 用户自定义标识符 */
} CAN_Instance;
#pragma pack()

/**
 * @brief CAN初始化配置结构体
 * @details 用于配置新建CAN实例的参数
 */
typedef struct
{
    CAN_HandleTypeDef *hcan;             /*!< CAN句柄指针 */
    uint32_t tx_id;                      /*!< CAN发送ID */
    uint32_t rx_id;                      /*!< CAN接收ID */
    void (*onCANRevMsg)(CAN_Instance *); /*!< CAN接收回调函数 */
    void *id;                            /*!< 用户自定义标识符 */
} CAN_Init_Config_s;

/**
 * @brief 初始化CAN实例
 * @param config CAN初始化配置结构体指针
 * @return CAN_Instance* 创建的CAN实例指针,失败返回NULL
 * @note
 * - 首次调用时会启动CAN服务
 * - 自动配置过滤器
 * - 支持实例去重
 */
CAN_Instance *initCANInstance(CAN_Init_Config_s *config);

/**
 * @brief 发送CAN消息
 * @param instance CAN实例指针
 * @return uint8_t 1:发送成功 0:发送失败
 */
uint8_t sendCANMsg(CAN_Instance *instance);

#endif // BSP_CAN_H
