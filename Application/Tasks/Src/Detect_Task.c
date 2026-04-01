/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file           : Detect_Task.c
 * @brief          : Detect task
 * @author         : Yan Yuanbin
 * @date           : 2023/04/27
 * @version        : v1.0
 ******************************************************************************
 * @attention      : None
 ******************************************************************************
 */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "cmsis_os.h"
#include "Detect_Task.h"
#include "remote_control.h"
#include "bsp_adc.h"
#include "bsp_buzzer.h"
#include "ui.h"
#include "COMM_Task.h"
#include "Motion_Task.h"
#include "referee_system.h"

// 红方 1
// 蓝方 101

#define UI_ID 101

/* USER CODE BEGIN Header_Detect_Task */

/**
 * @brief Function implementing the StartDetectTask thread.
 * @param argument: Not used
 * @retval None
 */
/* USER CODE END Header_Detect_Task */

TickType_t Detect_Task_SysTick = 0;

static void Limit_Value(float *Input, float Max, float Min);
static void UI_Init(void);
static void UI_Update(void);

void Detect_Task(void const *argument)
{
    /* USER CODE BEGIN Detect_Task */
    initVoltageMonitor(&voltage_monitor, 20.0f, 19.0f);
    /* Infinite loop */
    for (;;)
    {
        /* remote control moniter */
        Detect_Task_SysTick = osKernelSysTick();

        Remote_Message_Moniter(&remote_ctrl);

        updateMusicPlayer(&music_player);

        updateVoltageMonitor(&voltage_monitor);

        switch (getVoltageStatus(&voltage_monitor))
        {
        case VOLTAGE_NORMAL:
            break;
        case VOLTAGE_LOW:
            ItsMyGo();
            break;
        case VOLTAGE_CRITICAL:
            ItsMyGo();
            break;
        }

        UI_Init();
        UI_Update();

        osDelay(1);
    }
    /* USER CODE END Detect_Task */
}

TickType_t Init_Systick = 0;
TickType_t Update_Systick = 0;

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

static void UI_Init(void)
{
    ui_self_id = Referee_System_Info.robot_status.robot_id;
    // ui_self_id = UI_ID;

    if (comm.from_gimbal.is_reset_ui == 1)
    {
        if (Detect_Task_SysTick % 50 == 0 && Init_Systick == 0)
        {
            ui_init_g_cons_static();

            Init_Systick = Detect_Task_SysTick;
        }
        else if (Detect_Task_SysTick == Init_Systick + 50)
        {
            ui_init_g_chassis_dynamic();
        }
        else if (Detect_Task_SysTick == Init_Systick + 100)
        {
            ui_init_g_dynamic_key();
        }
        else if (Detect_Task_SysTick == Init_Systick + 150)
        {
            ui_init_g_gimbal_dynamic();
        }
        else if (Detect_Task_SysTick == Init_Systick + 200)
        {
            _ui_init_g_cons_static_2_0();
        }
        else if (Detect_Task_SysTick == Init_Systick + 250)
        {
            _ui_init_g_cons_static_2_1();
        }
        else if (Detect_Task_SysTick == Init_Systick + 300)
        {
            _ui_init_g_cons_static_2_2();
        }
        else if (Detect_Task_SysTick == Init_Systick + 350)
        {
            _ui_init_g_cons_static_2_3();
        }
        else if (Detect_Task_SysTick == Init_Systick + 400)
        {
            _ui_init_g_cons_static_2_4();
        }
        else if (Detect_Task_SysTick == Init_Systick + 450)
        {
            _ui_init_g_cons_static_2_5();
        }
        else if (Detect_Task_SysTick == Init_Systick + 500)
        {
            _ui_init_g_state_dynamic_0();
        }
        else if (Detect_Task_SysTick == Init_Systick + 550)
        {
            _ui_init_g_state_dynamic_1();
        }
        else if (Detect_Task_SysTick == Init_Systick + 600)
        {
            _ui_init_g_state_dynamic_2();
        }
        else if (Detect_Task_SysTick == Init_Systick + 650)
        {
            _ui_init_g_state_dynamic_3();
        }
        else if (Detect_Task_SysTick == Init_Systick + 700)
        {
            _ui_init_g_state_dynamic_4();
        }
        else if (Detect_Task_SysTick == Init_Systick + 750)
        {
            ui_init_g_cons_static_3();
        }
        else if (Detect_Task_SysTick == Init_Systick + 800)
        {
            Init_Systick = 0;
        }
    }
    else
    {
        Init_Systick = 0;
    }
}

// static void UI_Update(void)
// {
// 	if (comm.from_gimbal.is_reset_ui != 1)
// 	{
// 		if (Detect_Task_SysTick % 40 == 0 && Update_Systick == 0)
// 		{
// 			Update_Systick = Detect_Task_SysTick;

// 			// 1. 将 yaw_offset 从 -180~180 转换为 0~360
// 			float ui_yaw_angle = chassis.extra_func.yaw_offset;
// 			if (ui_yaw_angle < 0)
// 			{
// 				ui_yaw_angle += 360.0f;
// 			}

// 			// 2. 计算圆弧的中心、起始和结束角度
// 			float arc_mid = ui_yaw_angle;
// 			float arc_start = arc_mid - 20.0f;
// 			float arc_end = arc_mid + 20.0f;

// 			// 3. 处理角度溢出
// 			// RoboMaster UI系统通常接受0-65535范围内的角度值
// 			// 因此我们可以直接使用超过360的角度值
// 			if (arc_start < 0)
// 				arc_start += 360.0f;
// 			if (arc_end >= 360)
// 				arc_end -= 360.0f;

// 			// 4. 设置UI组件属性
// 			ui_g_chassis_dynamic_arc_positive_direction->start_angle = (uint16_t)arc_start;
// 			ui_g_chassis_dynamic_arc_positive_direction->end_angle = (uint16_t)arc_end;

// 			if (comm.from_gimbal.gimbal_state == GIMBAL_SNIPER)
// 			{
// 				ui_g_chassis_dynamic_arc_positive_direction->start_y = 740;
// 			}
// 			else
// 			{
// 				ui_g_chassis_dynamic_arc_positive_direction->start_y = 540;
// 			}

// 			ui_g_chassis_dynamic_arc_power_percent->end_angle = (uint16_t)(131 - 37 * ((100 - chassis.extra_func.total_energy_percent) * 0.01f));

// 			if (chassis.extra_func.total_energy_percent >= 60)
// 				ui_g_chassis_dynamic_arc_power_percent->color = 2;
// 			else if (chassis.extra_func.total_energy_percent < 60 && chassis.extra_func.total_energy_percent >= 30)
// 				ui_g_chassis_dynamic_arc_power_percent->color = 1;
// 			else if (chassis.extra_func.total_energy_percent < 30)
// 				ui_g_chassis_dynamic_arc_power_percent->color = 4;

// 			ui_g_chassis_dynamic_num_power_percent->number = (int32_t)(chassis.extra_func.total_energy_percent * 1000);

// 			ui_g_chassis_dynamic_arc_scup_percent->start_angle = (uint16_t)(229 + 37 * ((100 - super_cap.cap_percent) * 0.01f));

// 			if (super_cap.cap_percent >= 60)
// 				ui_g_chassis_dynamic_arc_scup_percent->color = 2;
// 			else if (super_cap.cap_percent < 60 && super_cap.cap_percent >= 30)
// 				ui_g_chassis_dynamic_arc_scup_percent->color = 1;
// 			else if (super_cap.cap_percent < 30)
// 				ui_g_chassis_dynamic_arc_scup_percent->color = 4;

// 			ui_g_chassis_dynamic_num_scup_percent->number = (int32_t)(super_cap.cap_percent * 1000);

// 			ui_update_g_chassis_dynamic();
// 		}

// 		else if (Detect_Task_SysTick == Update_Systick + 40)
// 		{
// 			Limit_Value(&comm.from_gimbal.pitch_angle, 10, -45);
// 			float percentage = (comm.from_gimbal.pitch_angle - (-45.0f)) / (10.0f - (-45.0f));
// 			ui_g_gimbal_dynamic_arc_gimbal_pitch->end_angle = (uint16_t)(313 - 39 * percentage);
// 			ui_g_gimbal_dynamic_num_gimbal_pitch->number = (int32_t)(-comm.from_gimbal.pitch_angle * 1000);

// 			ui_update_g_gimbal_dynamic();
// 		}

// 		else if (Detect_Task_SysTick == Update_Systick + 80)
// 		{
// 			if (super_cap.power_out_flag == 1)
// 			{
// 				ui_g_dynamic_key_flag_supercup->color = 2;
// 			}
// 			else
// 			{
// 				ui_g_dynamic_key_flag_supercup->color = 1;
// 			}

// 			if (comm.from_gimbal.gunpowder_index == 0)
// 			{
// 				ui_g_dynamic_key_arc_bullet_speed_key->start_angle = 47;
// 				ui_g_dynamic_key_arc_bullet_speed_key->end_angle = 49;
// 			}
// 			else if (comm.from_gimbal.gunpowder_index == 1)
// 			{
// 				ui_g_dynamic_key_arc_bullet_speed_key->start_angle = 57.5f;
// 				ui_g_dynamic_key_arc_bullet_speed_key->end_angle = 59.5f;
// 			}
// 			else if (comm.from_gimbal.gunpowder_index == 2)
// 			{
// 				ui_g_dynamic_key_arc_bullet_speed_key->start_angle = 66;
// 				ui_g_dynamic_key_arc_bullet_speed_key->end_angle = 68;
// 			}
// 			else if (comm.from_gimbal.gunpowder_index == 3)
// 			{
// 				ui_g_dynamic_key_arc_bullet_speed_key->start_angle = 76.5f;
// 				ui_g_dynamic_key_arc_bullet_speed_key->end_angle = 78.5f;
// 			}
// 			else if (comm.from_gimbal.gunpowder_index == 4)
// 			{
// 				ui_g_dynamic_key_arc_bullet_speed_key->start_angle = 85;
// 				ui_g_dynamic_key_arc_bullet_speed_key->end_angle = 87;
// 			}

// 			ui_update_g_dynamic_key();
// 		}

// 		else if (Detect_Task_SysTick == Update_Systick + 120)
// 		{
// 			if (chassis.extra_func.is_lockdown == 1)
// 			{
// 				strcpy(ui_g_state_dynamic_text_chassis_state->string, "LOCKED");
// 				ui_g_state_dynamic_text_chassis_state->color = 2;
// 			}
// 			else
// 			{
// 				strcpy(ui_g_state_dynamic_text_chassis_state->string, "CONST");
// 				ui_g_state_dynamic_text_chassis_state->color = 1;
// 			}

// 			_ui_update_g_state_dynamic_0();
// 		}

// 		else if (Detect_Task_SysTick == Update_Systick + 160)
// 		{
// 			if (comm.from_gimbal.is_gimbal_locked == 1)
// 			{
// 				strcpy(ui_g_state_dynamic_text_gimbal_state->string, "LOCKED");
// 				ui_g_state_dynamic_text_gimbal_state->color = 2;
// 			}
// 			else
// 			{
// 				strcpy(ui_g_state_dynamic_text_gimbal_state->string, "CONST");
// 				ui_g_state_dynamic_text_gimbal_state->color = 1;
// 			}

// 			_ui_update_g_state_dynamic_1();
// 		}

// 		else if (Detect_Task_SysTick == Update_Systick + 200)
// 		{
// 			if (comm.from_gimbal.is_autoaim_locked == 1 && comm.from_gimbal.gimbal_state == GIMBAL_AUTOAIM)
// 			{
// 				strcpy(ui_g_state_dynamic_text_autoaim_state->string, "TAKE_OVER");
// 				ui_g_state_dynamic_text_autoaim_state->color = 2;
// 			}
// 			else if (comm.from_gimbal.is_autoaim_locked != 1 && comm.from_gimbal.gimbal_state == GIMBAL_AUTOAIM)
// 			{
// 				strcpy(ui_g_state_dynamic_text_autoaim_state->string, "ONLINE");
// 				ui_g_state_dynamic_text_autoaim_state->color = 1;
// 			}
// 			else if (comm.from_gimbal.gimbal_state != GIMBAL_AUTOAIM)
// 			{
// 				strcpy(ui_g_state_dynamic_text_autoaim_state->string, "OFFLINE  ");
// 				ui_g_state_dynamic_text_autoaim_state->color = 4;
// 			}

// 			_ui_update_g_state_dynamic_2();
// 		}

// 		else if (Detect_Task_SysTick == Update_Systick + 240)
// 		{
// 			if (comm.from_gimbal.camera_state == 1)
// 			{
// 				strcpy(ui_g_state_dynamic_text_mini_p_state->string, "HIGH");
// 				ui_g_state_dynamic_text_mini_p_state->color = 2;
// 			}
// 			else if (comm.from_gimbal.camera_state == 0)
// 			{
// 				strcpy(ui_g_state_dynamic_text_mini_p_state->string, "LOW");
// 				ui_g_state_dynamic_text_mini_p_state->color = 1;
// 			}

// 			_ui_update_g_state_dynamic_4();
// 		}

// 		else if (Detect_Task_SysTick == Update_Systick + 280)
// 		{
// 			if (super_cap.cap_percent < 30 && super_cap.power_out_flag == 1)
// 			{
// 				_ui_init_g_warning_dynamic_0();
// 			}
// 			else
// 			{
// 				_ui_remove_g_warning_dynamic_0();
// 			}
// 		}

// 		else if (Detect_Task_SysTick == Update_Systick + 320)
// 		{
// 			if (comm.to_gimbal.init_trigger_cnt == 0)
// 			{
// 				_ui_init_g_warning_dynamic_1();
// 			}
// 			else
// 			{
// 				_ui_remove_g_warning_dynamic_1();
// 			}
// 		}

// 		else if (Detect_Task_SysTick == Update_Systick + 360)
// 		{
// 			Update_Systick = 0;
// 		}
// 	}
// 	else
// 	{
// 		Update_Systick = 0;
// 	}
// }

static void UI_Update(void)
{
    static uint32_t last_update_time = 0;
    uint32_t current_time = osKernelSysTick();

    // 静态帧计数器，用于管理不同更新频率
    static uint16_t frame_counter = 0;

    // 检查是否需要更新UI (30Hz = 每33ms更新一次)
    if ((current_time - last_update_time >= 35) && (comm.from_gimbal.is_reset_ui != 1))
    {
        // 更新时间戳
        last_update_time = current_time;
        frame_counter++;

        // 选择当前帧要更新的UI元素
        uint8_t ui_update_state = 255; // 默认无效值

        // 使用模10来确保每个UI元素都有独立的更新周期
        switch (frame_counter % 12)
        {
        case 0:
            ui_update_state = 0; // 底盘UI
            break;
        case 1:
            ui_update_state = 1; // 云台UI
            break;
        case 2:
            ui_update_state = 3; // 动态按键UI
            break;
        case 3:
            ui_update_state = 4; // 底盘状态
            break;
        case 4:
            ui_update_state = 5; // 云台状态
            break;
        case 5:
            ui_update_state = 6; // 自瞄状态
            break;
        case 6:
            ui_update_state = 7; // 相机状态
            break;
        case 7:
            ui_update_state = 8; // 拨弹盘状态
            break;
        case 8:
            ui_update_state = 0; // 再次更新底盘UI (高优先级)
            break;
        case 9:
            ui_update_state = 1; // 再次更新云台UI (高优先级)
            break;
        case 10:
            // 交替更新警告UI
            ui_update_state = (frame_counter % 20 < 10) ? 9 : 10;

            // 重置计数器防止溢出
            if (frame_counter >= 120)
            {
                frame_counter = 0;
            }
            break;
        }

        // 根据ui_update_state决定更新哪个元素
        switch (ui_update_state)
        {
        case 0: // 底盘动态UI
        {
            // 底盘偏航角UI更新
            float ui_yaw_angle = chassis.extra_func.yaw_offset_360;

            // 将角度转换为0-360范围
            if (ui_yaw_angle < 0)
            {
                ui_yaw_angle += 360.0f;
            }

            float arc_start = ui_yaw_angle - 20.0f;
            float arc_end = ui_yaw_angle + 20.0f;

            if (arc_start < 0)
                arc_start += 360.0f;
            if (arc_end >= 360)
                arc_end -= 360.0f;

            ui_g_chassis_dynamic_arc_positive_direction->start_angle = (uint16_t)arc_start;
            ui_g_chassis_dynamic_arc_positive_direction->end_angle = (uint16_t)arc_end;

            // 设置底盘方向位置
            ui_g_chassis_dynamic_arc_positive_direction->rx =
                (comm.from_gimbal.gimbal_state == GIMBAL_SNIPER) ? 195 : 95;
            ui_g_chassis_dynamic_arc_positive_direction->ry =
                (comm.from_gimbal.gimbal_state == GIMBAL_SNIPER) ? 195 : 95;

            // 超级电容百分比UI
            ui_g_chassis_dynamic_arc_scup_percent->start_angle =
                (uint16_t)(229 + 37 * ((100 - super_cap.cap_percent) * 0.01f));

            if (super_cap.cap_percent >= 60)
                ui_g_chassis_dynamic_arc_scup_percent->color = 2;
            else if (super_cap.cap_percent >= 30)
                ui_g_chassis_dynamic_arc_scup_percent->color = 1;
            else
                ui_g_chassis_dynamic_arc_scup_percent->color = 4;

            ui_g_chassis_dynamic_num_scup_percent->number = (int32_t)(super_cap.cap_percent * 1000);

            // 能量百分比UI
            float energy_percent = chassis.extra_func.total_energy_percent;
            ui_g_chassis_dynamic_arc_power_percent->end_angle =
                (uint16_t)(131 - 37 * ((100 - energy_percent) * 0.01f));

            if (energy_percent >= 60)
                ui_g_chassis_dynamic_arc_power_percent->color = 2;
            else if (energy_percent >= 30)
                ui_g_chassis_dynamic_arc_power_percent->color = 1;
            else
                ui_g_chassis_dynamic_arc_power_percent->color = 4;

            ui_g_chassis_dynamic_num_power_percent->number = (int32_t)(energy_percent * 1000);

            // 发送底盘UI更新
            ui_update_g_chassis_dynamic();
            break;
        }

        case 1: // 云台动态UI
        {
            // 云台俯仰角UI更新
            Limit_Value(&comm.from_gimbal.pitch_angle, 10, -45);
            float pitch = comm.from_gimbal.pitch_angle;

            float percentage = (pitch - (-45.0f)) / (10.0f - (-45.0f));
            ui_g_gimbal_dynamic_arc_gimbal_pitch->end_angle = (uint16_t)(313 - 39 * percentage);
            ui_g_gimbal_dynamic_num_gimbal_pitch->number = (int32_t)(-pitch * 1000);

            // 发送云台UI更新
            ui_update_g_gimbal_dynamic();
            break;
        }

        case 3: // 动态按键UI和超级电容UI
        {
            // 超级电容开关状态
            ui_g_dynamic_key_flag_supercup->color = (super_cap.power_out_flag == 1) ? 2 : 4;

            // 火药索引UI
            float bullet_angle = 0;
            switch (comm.from_gimbal.gunpowder_index)
            {
            case 0:
                bullet_angle = 48;
                break;
            case 1:
                bullet_angle = 58.5f;
                break;
            case 2:
                bullet_angle = 67;
                break;
            case 3:
                bullet_angle = 77.5f;
                break;
            case 4:
                bullet_angle = 86;
                break;
            }
            ui_g_dynamic_key_arc_bullet_speed_key->start_angle = bullet_angle - 1;
            ui_g_dynamic_key_arc_bullet_speed_key->end_angle = bullet_angle + 1;

            // 发送动态按键UI更新
            ui_update_g_dynamic_key();
            break;
        }

        case 4: // 底盘状态文本
        {
            // 底盘状态文本
            if (chassis.extra_func.is_lockdown == 1)
            {
                strcpy(ui_g_state_dynamic_text_chassis_state->string, "LOCKED");
                ui_g_state_dynamic_text_chassis_state->color = 2;
            }
            else
            {
                if (chassis.state == CHASSIS_FOLLOW)
                {
                    strcpy(ui_g_state_dynamic_text_chassis_state->string, "FOLLOW");
                    ui_g_state_dynamic_text_chassis_state->color = 1;
                }
                else if (chassis.state == CHASSIS_SPIN)
                {
                    strcpy(ui_g_state_dynamic_text_chassis_state->string, "SPIN ");
                    ui_g_state_dynamic_text_chassis_state->color = 1;
                }
            }

            // 发送底盘状态文本更新
            _ui_update_g_state_dynamic_0();
            break;
        }

        case 5: // 云台状态文本
        {
            // 云台状态文本
            if (comm.from_gimbal.is_gimbal_locked == 1)
            {
                strcpy(ui_g_state_dynamic_text_gimbal_state->string, "LOCKED");
                ui_g_state_dynamic_text_gimbal_state->color = 2;
            }
            else
            {
                strcpy(ui_g_state_dynamic_text_gimbal_state->string, "CONST");
                ui_g_state_dynamic_text_gimbal_state->color = 1;
            }

            // 发送云台状态文本更新
            _ui_update_g_state_dynamic_1();
            break;
        }

        case 6: // 自瞄状态文本
        {
            // 自瞄状态文本
            if (comm.from_gimbal.is_autoaim_locked == 1 && comm.from_gimbal.gimbal_state == GIMBAL_AUTOAIM)
            {
                strcpy(ui_g_state_dynamic_text_autoaim_state->string, "TAKE_OVER");
                ui_g_state_dynamic_text_autoaim_state->color = 2;
            }
            else if (comm.from_gimbal.is_autoaim_locked != 1 && comm.from_gimbal.gimbal_state == GIMBAL_AUTOAIM)
            {
                strcpy(ui_g_state_dynamic_text_autoaim_state->string, "ONLINE");
                ui_g_state_dynamic_text_autoaim_state->color = 1;
            }
            else
            {
                strcpy(ui_g_state_dynamic_text_autoaim_state->string, "OFFLINE ");
                ui_g_state_dynamic_text_autoaim_state->color = 4;
            }

            // 发送自瞄状态文本更新
            _ui_update_g_state_dynamic_2();
            break;
        }

        case 7: // 相机状态文本
        {
            // 相机状态文本
            if (comm.from_gimbal.camera_state == 1)
            {
                strcpy(ui_g_state_dynamic_text_mini_p_state->string, "HIGH");
                ui_g_state_dynamic_text_mini_p_state->color = 2;
            }
            else
            {
                strcpy(ui_g_state_dynamic_text_mini_p_state->string, "LOW");
                ui_g_state_dynamic_text_mini_p_state->color = 1;
            }

            // 发送相机状态文本更新
            _ui_update_g_state_dynamic_4();
            break;
        }

        case 8: // 拨弹盘状态文本
        {
            if (comm.from_gimbal.trigger.Data.current > 12000)
            {
                static uint32_t stuck_cnt = 0;
                stuck_cnt++;

                if (stuck_cnt > 1200)
                {
                    strcpy(ui_g_state_dynamic_text_trigger_state->string, "STUCK");
                    ui_g_state_dynamic_text_trigger_state->color = 4;
                    stuck_cnt = 0;
                }
            }
            else
            {
                if (comm.from_gimbal.trigger_reload)
                {
                    strcpy(ui_g_state_dynamic_text_trigger_state->string, "RELOAD");
                    ui_g_state_dynamic_text_trigger_state->color = 1;
                }
                else
                {
                    strcpy(ui_g_state_dynamic_text_trigger_state->string, "READY");
                    ui_g_state_dynamic_text_trigger_state->color = 2;
                }
            }

            _ui_update_g_state_dynamic_3();
            break;
        }

        case 9: // 电容警告
        {
            // 电容警告
            if (super_cap.cap_percent < 30 && super_cap.power_out_flag == 1)
            {
                _ui_init_g_warning_dynamic_0();
            }
            else
            {
                _ui_remove_g_warning_dynamic_0();
            }
            break;
        }

        case 10: // 触发器警告
        {
            // 触发器警告
            if (comm.to_gimbal.init_trigger_cnt == 0)
            {
                _ui_init_g_warning_dynamic_1();
            }
            else
            {
                _ui_remove_g_warning_dynamic_1();
            }
            break;
        }
        }
    }
}
