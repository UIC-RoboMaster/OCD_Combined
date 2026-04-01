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
#include <stdbool.h>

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
 * @brief 音符结构体，包含音符类型和持续时间
 */
typedef struct
{
    Note_Type note;    // 音符
    uint16_t duration; // 持续时间(ms)
} Music_Note_s;

/**
 * @brief 音乐播放器结构体，用于管理音乐播放状态
 */
typedef struct
{
    const Music_Note_s *notes; // 音符序列指针
    uint16_t total_notes;      // 音符总数
    uint16_t current_note;     // 当前播放的音符索引
    uint32_t note_start_time;  // 当前音符开始播放的时间戳
    bool is_playing;           // 是否正在播放
    uint32_t start_time;       // 新增：开始播放的总时间戳
    uint32_t max_duration;     // 新增：最大播放时长(ms)
} Music_Player_s;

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
 * @brief 更新音乐播放器状态
 * @param player 音乐播放器指针
 * @details 检查当前音符是否播放完成，需要在主循环中定期调用
 * @note 实现非阻塞式音乐播放的核心函数
 */
void updateMusicPlayer(Music_Player_s *player);

/**
 * @brief 开始播放音乐序列
 * @param player 音乐播放器指针
 * @param notes 音符序列
 * @param total_notes 音符数量
 * @param max_duration 最大播放时长(ms)，0表示不限制
 * @details 初始化播放器状态并开始播放第一个音符
 */
void startMusicPlay(Music_Player_s *player, const Music_Note_s *notes, uint16_t total_notes, uint32_t max_duration);

/**
 * @brief 停止音乐播放
 * @param player 音乐播放器指针
 * @details 停止播放并关闭蜂鸣器输出
 */
void stopMusicPlay(Music_Player_s *player);

/** @brief 全局音乐播放器实例 */
extern Music_Player_s music_player;

/**
 * @brief 你愿意和我组一辈子乐队吗
 */
void ItsMyGo(void);

/**
 * @brief 用户初始化成功提示音
 */
void UserInitSuccess(void);

/**
 * @brief 用户切换模式的提示音1
 */
void UserCheckoutMode1(void);

/**
 * @brief 用户切换模式的提示音0
 */
void UserCheckoutMode0(void);

#endif // BSP_BUZZER_H
