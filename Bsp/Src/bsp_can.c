/**
 * @file bsp_can.c
 * @brief CAN总线板级驱动包实现
 * @details 实现了CAN总线的配置、发送和接收功能
 * @author Gao Xing
 * @date 2025/2/5
 * @version 1.0
 *
 * @note
 * - 使用面向对象方式封装
 * - 动态接收邮箱功能
 *
 * @see https://gitee.com/hnuyuelurm/basic_framework/tree/master/bsp/can
 */

#include "bsp_can.h"
#include "bsp_buzzer.h"
#include <string.h>
#include <stdlib.h>

/**
 * @brief CAN实例数组，用于管理所有注册的CAN实例
 * @note 最大支持CAN_REGISTER_MAX_CNT个实例
 */
static CAN_Instance *can_instance[CAN_REGISTER_MAX_CNT] = {NULL};
/**
 * @brief CAN实例计数器
 */
static uint8_t idx;

/**
 * @brief 添加CAN过滤器
 * @details 为指定的CAN实例配置接收过滤器
 * @param instance CAN实例指针
 * @note
 * - CAN1使用过滤器0-13
 * - CAN2使用过滤器14-27
 * - 使用ID列表模式进行过滤
 */
static void addCANFilter(CAN_Instance *instance)
{
    CAN_FilterTypeDef can_filter_conf = {0};
    static uint8_t can1_filter_idx = 0, can2_filter_idx = 14;
    can_filter_conf.FilterMode = CAN_FILTERMODE_IDLIST;
    can_filter_conf.FilterScale = CAN_FILTERSCALE_16BIT;
    can_filter_conf.SlaveStartFilterBank = 14;
    can_filter_conf.FilterBank = instance->hcan == &hcan1 ? (can1_filter_idx++) : (can2_filter_idx++);
    can_filter_conf.FilterFIFOAssignment = (instance->tx_id & 1) ? CAN_RX_FIFO0 : CAN_RX_FIFO1;
    can_filter_conf.FilterIdLow = instance->rx_id << 5;
    can_filter_conf.FilterActivation = CAN_FILTER_ENABLE;

    HAL_CAN_ConfigFilter(instance->hcan, &can_filter_conf);
}
//------------------------------------------------------------------------------

/**
 * @brief 启动CAN服务
 * @details 初始化并启动CAN外设，使能接收中断
 * @note 同时启动CAN1和CAN2
 */
static void startCANService(void)
{
    HAL_CAN_Start(&hcan1);
    HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING);
    HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO1_MSG_PENDING);
    HAL_CAN_Start(&hcan2);
    HAL_CAN_ActivateNotification(&hcan2, CAN_IT_RX_FIFO0_MSG_PENDING);
    HAL_CAN_ActivateNotification(&hcan2, CAN_IT_RX_FIFO1_MSG_PENDING);
}
//------------------------------------------------------------------------------

/**
 * @brief 初始化CAN实例
 * @param config CAN初始化配置结构体指针
 * @return CAN_Instance* 创建的CAN实例指针，失败返回NULL
 * @note
 * - 首次调用时会自动启动CAN服务
 * - 自动配置过滤器
 * - 支持实例去重
 */
CAN_Instance *initCANInstance(CAN_Init_Config_s *config)
{
    if (!idx)
    {
        startCANService();
    }
    if (idx >= CAN_REGISTER_MAX_CNT)
    {
        while (1)
            ItsMyGo();
    }
    for (uint8_t i = 0; i < idx; i++)
    {
        if (can_instance[i]->hcan == config->hcan && can_instance[i]->rx_id == config->rx_id)
        {
            while (1)
                ItsMyGo();
        }
    }

    CAN_Instance *instance = (CAN_Instance *)malloc(sizeof(CAN_Instance));
    if (instance == NULL)
    {
        return NULL;
    }
    memset(instance, 0, sizeof(CAN_Instance));

    instance->hcan = config->hcan;
    instance->tx_id = config->tx_id;
    instance->tx_header.StdId = config->tx_id;
    instance->tx_header.IDE = CAN_ID_STD;
    instance->tx_header.RTR = CAN_RTR_DATA;
    instance->tx_header.DLC = 0x08;
    instance->rx_id = config->rx_id;
    instance->onCANRevMsg = config->onCANRevMsg;
    instance->id = config->id;

    addCANFilter(instance);
    can_instance[idx++] = instance;

    return instance;
}
//------------------------------------------------------------------------------

/**
 * @brief 发送CAN消息
 * @param instance CAN实例指针
 * @return uint8_t 1:发送成功 0:发送失败
 */
uint8_t sendCANMsg(CAN_Instance *instance)
{
    if (HAL_CAN_AddTxMessage(instance->hcan, &instance->tx_header, instance->tx_data, &instance->tx_mailbox))
    {
        return 0;
    }
    return 1;
}
//------------------------------------------------------------------------------

/**
 * @brief CAN接收FIFO处理函数
 * @details 处理CAN FIFO中的待处理消息
 * @param hcan CAN句柄指针
 * @param fifox FIFO编号(CAN_RX_FIFO0/CAN_RX_FIFO1)
 * @note
 * - 自动匹配接收回调函数
 */
static void CANRxFifoxHandler(CAN_HandleTypeDef *hcan, uint32_t fifox)
{
    CAN_RxHeaderTypeDef rx_header;
    uint8_t rx_buff[8];

    while (HAL_CAN_GetRxFifoFillLevel(hcan, fifox))
    {
        HAL_CAN_GetRxMessage(hcan, fifox, &rx_header, rx_buff);
        for (uint8_t i = 0; i < idx; i++)
        {
            if (can_instance[i]->hcan == hcan && can_instance[i]->rx_id == rx_header.StdId)
            {
                if (can_instance[i]->onCANRevMsg != NULL)
                {
                    can_instance[i]->rx_len = rx_header.DLC;
                    memcpy(can_instance[i]->rx_data, rx_buff, can_instance[i]->rx_len);
                    can_instance[i]->onCANRevMsg(can_instance[i]);
                }
                else
                {
                    while (1)
                        ItsMyGo();
                }
            }
        }
    }
}
//------------------------------------------------------------------------------

/**
 * @brief CAN FIFO0接收中断回调函数
 * @param hcan CAN句柄指针
 */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    CANRxFifoxHandler(hcan, CAN_RX_FIFO0);
}
//------------------------------------------------------------------------------

/**
 * @brief CAN FIFO1接收中断回调函数
 * @param hcan CAN句柄指针
 */
void HAL_CAN_RxFifo1MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    CANRxFifoxHandler(hcan, CAN_RX_FIFO1);
}
//------------------------------------------------------------------------------
