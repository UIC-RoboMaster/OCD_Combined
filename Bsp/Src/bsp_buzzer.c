/**
 * @file bsp_buzzer.c
 * @brief Buzzer control encapsulates implementation.
 * @author Gao Xing
 * @date 2025/2/9
 * @version 1.0
 */

#include "bsp_buzzer.h"

/**
 * @brief 启动蜂鸣器
 */
void startBuzzer(void)
{
    HAL_TIM_Base_Start(&htim4);
    HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_3);
}

/**
 * @brief 停止蜂鸣器
 */
void stopBuzzer(void)
{
    __HAL_TIM_SetCompare(&htim4, TIM_CHANNEL_3, 0);
}

/**
 * @brief 设置蜂鸣器频率
 * @param frequency 频率值
 */
static void setBuzzerFrequency(float frequency)
{
    uint32_t psc = 319; // 预分频值
    uint32_t arr = (uint32_t)((TIM_CLOCK_FREQ / ((psc + 1) * frequency)) - 1);

    __HAL_TIM_PRESCALER(&htim4, psc);
    __HAL_TIM_SET_AUTORELOAD(&htim4, arr);
    __HAL_TIM_SetCompare(&htim4, TIM_CHANNEL_3, arr / 2); // 设置占空比为 50%
}

/**
 * @brief 播放指定音符
 * @param note 音符类型
 */
void playNote(Note_Type note)
{
    float frequency;
    switch (note)
    {
    case NOTE_DO:
        frequency = 523.25; // Do (C5)
        break;
    case NOTE_RE:
        frequency = 587.33; // Re (D5)
        break;
    case NOTE_MI:
        frequency = 659.25; // Mi (E5)
        break;
    case NOTE_FA:
        frequency = 698.46; // Fa (F5)
        break;
    case NOTE_SO:
        frequency = 783.99; // So (G5)
        break;
    case NOTE_LA:
        frequency = 880.00; // La (A5)
        break;
    case NOTE_SI:
        frequency = 987.77; // Si (B5)
        break;
    default:
        return; // 无效的音符
    }
    setBuzzerFrequency(frequency);
}

/**
 * @brief 你愿意和我组一辈子乐队吗
 */
void ItsMyGo(void)
{
    startBuzzer();
    playNote(NOTE_MI);
    HAL_Delay(800);
    playNote(NOTE_RE);
    HAL_Delay(400);
    playNote(NOTE_DO);
    HAL_Delay(800);
    playNote(NOTE_RE);
    HAL_Delay(400);
    playNote(NOTE_MI);
    HAL_Delay(400);
    playNote(NOTE_FA);
    HAL_Delay(200);
    playNote(NOTE_MI);
    HAL_Delay(400);
    playNote(NOTE_RE);
    HAL_Delay(800);
}
