/**
 * @file bsp_buzzer.h
 * @brief Buzzer control encapsulates implementation.
 * @author Gao Xing
 * @date 2025/2/9
 * @version 1.0
 */

#ifndef BSP_BUZZER_H
#define BSP_BUZZER_H

#include "tim.h"

extern TIM_HandleTypeDef htim4;

#define TIM_CLOCK_FREQ 84000000 ///< 定时器时钟频率为 84 MHz

/**
 * @brief 音符类型枚举
 */
typedef enum
{
    NOTE_DO = 0, ///< Do (C5)
    NOTE_RE,     ///< Re (D5)
    NOTE_MI,     ///< Mi (E5)
    NOTE_FA,     ///< Fa (F5)
    NOTE_SO,     ///< So (G5)
    NOTE_LA,     ///< La (A5)
    NOTE_SI      ///< Si (B5)
} Note_Type;

/**
 * @brief 启动蜂鸣器
 */
void startBuzzer(void);

/**
 * @brief 停止蜂鸣器
 */
void stopBuzzer(void);

/**
 * @brief 播放指定音符
 * @param note 音符类型
 */
void playNote(Note_Type note);

/**
 * @brief 你愿意和我组一辈子乐队吗
 */
void ItsMyGo(void);

#endif // BSP_BUZZER_H
