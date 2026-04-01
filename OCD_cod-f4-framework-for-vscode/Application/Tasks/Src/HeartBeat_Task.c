#include "HeartBeat_Task.h"
#include "INS_Task.h"
#include "remote_control.h"
#include "minipc.h"
#include "bsp_can.h"

#define TRIGGER_ANGLE_STEP 159.04064125f // 拨弹一发的角度
#define TRIGGER_STUCK_CURRENT -13000     // 拨弹卡弹电流阈值
#define GUNPOWDER_STUCK_CURRENT 18000    // 摩擦轮卡死电流阈值 //TODO
#define RELOAD_TIMEOUT 0.8f              // 重装填缓冲时间
#define STUCK_TIMEOUT 0.6f               // 卡弹检测超时时间
#define REMOTE_THRESHOLD_HIGH 330        // 遥控器高阈值
#define REMOTE_THRESHOLD_LOW -330        // 遥控器低阈值

System_State_s main_state;

Fire_Control_Output_s fire_control;

CAN_Instance *b2b_comm;

B2B_Rev_s b2b_rev;

B2B_Send_s b2b_send;

// 将一些主要函数进一步封装，以便于直接在FreeRTOS中调用
static void initHeartBeatTask(void)
{
    initB2BComm();
    initFireControl(&fire_control);
}

static void HERO_HEARTBEAT(void)
{
    // 更新状态机并获取当前状态
    main_state = updateStateMachine(
        remote_ctrl.rc.s[1],
        remote_ctrl.rc.s[0],
        remote_ctrl.online_cnt);

    sendGimbalMsg();
    FireControl(&fire_control, 0, 0, remote_ctrl.rc.ch[4]); // todo
}
//--------------------------------------------------------------------------------------------

// 以下为通用的工具类函数，目前只有一个

// 获取当前时间
static inline float getCurrentTime(void)
{
    return HAL_GetTick() * 1e-3f;
}
//--------------------------------------------------------------------------------------------

// 以下为主状态机相关内容

// 状态转换表
static const State_Transition_s state_table[] = {
    // 关机状态 (s1 = DOWN)
    {SWITCH_DOWN, SWITCH_DOWN || SWITCH_MID || SWITCH_UP, {CHASSIS_DISABLE, GIMBAL_DISABLE, FIRING_OFFLINE}},

    // 恒定模式 (s1 = MID)
    {SWITCH_MID, SWITCH_DOWN, {CHASSIS_DISABLE, GIMBAL_CONSTANT, FIRING_OFFLINE}},

    {SWITCH_MID, SWITCH_MID, {CHASSIS_FOLLOW, GIMBAL_CONSTANT, FIRING_OFFLINE}},

    {SWITCH_MID, SWITCH_UP, {CHASSIS_SPINNING, GIMBAL_CONSTANT, FIRING_OFFLINE}},

    // 战斗模式 (s1 = UP)
    {SWITCH_UP, SWITCH_DOWN, {CHASSIS_LOCKDOWN, GIMBAL_CONSTANT, FIRING_ONLINE}},

    {SWITCH_UP, SWITCH_MID, {CHASSIS_LOCKDOWN, GIMBAL_AUTOAIM, FIRING_ONLINE}},

    {SWITCH_UP, SWITCH_UP, {CHASSIS_LOCKDOWN, GIMBAL_SNIPER, FIRING_ONLINE}}};

// 子状态转换表
static const Gimbal_Sub_Trans_s sub_state_table[] = {

    {GIMBAL_CONSTANT, GIMBAL_SUB_LOCKDOWN},
    {GIMBAL_SNIPER, GIMBAL_SUB_LOCKDOWN},
};

// 更新状态机
static System_State_s updateStateMachine(uint8_t s1, uint8_t s0, uint16_t online_cnt)
{
    static System_State_s current_state = {
        .chassis_state = CHASSIS_DISABLE,
        .gimbal_state = GIMBAL_DISABLE,
        .gimbal_sub_state = GIMBAL_SUB_NONE,
        .firing_state = FIRING_OFFLINE};

    static float last_input_time = 0;
    float current_time = getCurrentTime();

    // 1. 检查离线状态
    if (online_cnt <= 50)
    {
        current_state.chassis_state = CHASSIS_DISABLE;
        current_state.gimbal_state = GIMBAL_DISABLE;
        current_state.gimbal_sub_state = GIMBAL_SUB_NONE;
        current_state.firing_state = FIRING_OFFLINE;
        return current_state;
    }

    // 2. 更新主状态
    for (uint8_t i = 0; i < sizeof(state_table) / sizeof(State_Transition_s); i++)
    {
        if (state_table[i].s1 == s1 && state_table[i].s0 == s0)
        {
            current_state = state_table[i].next_state;
            break;
        }
    }

    // 3. 更新子状态
    bool has_input = (fabs(remote_ctrl.rc.ch[0]) > 10 || fabs(remote_ctrl.rc.ch[1]) > 10);

    // 遍历子状态转换表
    if (has_input)
    {
        last_input_time = current_time;
        current_state.gimbal_sub_state = GIMBAL_SUB_NONE;
    }
    else if (current_time - last_input_time > 1.2f)
    {
        // 遍历子状态转换表
        for (uint8_t i = 0; i < sizeof(sub_state_table) / sizeof(Gimbal_Sub_Trans_s); i++)
        {
            if (sub_state_table[i].parent_state == current_state.gimbal_state)
            {
                current_state.gimbal_sub_state = sub_state_table[i].next_sub_state;
                break;
            }
        }
    }

    return current_state;
}
//--------------------------------------------------------------------------------------------

// 以下火控相关内容，火控作为主状态机的一个子状态机

// 初始化火控
static void initFireControl(Fire_Control_Output_s *fc)
{
    fc->state = FIRE_STATE_IDLE;
    fc->target_angle = 0.0f;
    fc->target_speed = 0.0f;
    fc->speed_level = 0;
    fc->explosive_payload[0] = 5300;
    fc->explosive_payload[1] = 5350;
    fc->explosive_payload[2] = 5400;
    fc->explosive_payload[3] = 5450;
    fc->explosive_payload[4] = 5500;
    fc->explosive_payload[5] = 5550;
    fc->explosive_payload[6] = 5600;
    fc->explosive_payload[7] = 5650;
    fc->explosive_payload[8] = 5700;
    fc->explosive_payload[9] = 5750;
    fc->explosive_payload[10] = -2000;
}

// 检查状态转换条件
static Fire_State_Transition_e checkFireStateTransition(
    const Fire_Control_Output_s *fc,
    const Fire_Control_Input_s *input)
{
    if (input->parent_state == FIRING_OFFLINE)
    {
        return FIRE_TRANSITION_TO_IDLE;
    }

    if (input->parent_state == FIRING_ONLINE)
    {
        return FIRE_TRANSITION_TO_READY;
    }

    // 如果是空闲状态，不进行任何检测
    if (fc->state == FIRE_STATE_IDLE)
    {
        return FIRE_TRANSITION_NONE;
    }

    // 1. 最高优先级：安全检查与恢复
    // 1.1 检查过热状态
    if (input->barrel_heat > 500)
    {
        return FIRE_TRANSITION_TO_OVERHEAT;
    }
    // 1.2 从过热状态恢复
    if (fc->state == FIRE_STATE_OVERHEAT && input->barrel_heat <= 500)
    {
        return FIRE_TRANSITION_TO_READY;
    }

    // 2. 故障状态处理（高优先级）
    // 2.1 拨弹卡弹状态处理
    if (fc->state == FIRE_STATE_TRIGGER_STUCK)
    {
        // 只有当电流恢复正常才能退出卡弹状态
        if (input->trigger_current >= -TRIGGER_STUCK_CURRENT - 1000 &&
            input->current_time - input->stuck_time > STUCK_TIMEOUT * 2)
        {
            return FIRE_TRANSITION_TO_READY;
        }
        return FIRE_TRANSITION_NONE;
    }

    // 2.2 摩擦轮卡停状态处理
    if (fc->state == FIRE_STATE_GUNPOWDER_STUCK)
    {
        // 只有当摩擦轮电流恢复正常才能退出卡停状态
        if (input->gunpowder_current < GUNPOWDER_STUCK_CURRENT - 1000 &&
            input->current_time - input->stuck_time > STUCK_TIMEOUT * 2)
        {
            return FIRE_TRANSITION_TO_READY;
        }
        return FIRE_TRANSITION_NONE;
    }

    // 3. 故障检测（次高优先级）
    // 3.1 检查拨弹卡弹
    if (input->trigger_current <= TRIGGER_STUCK_CURRENT &&
        input->current_time - input->stuck_time > STUCK_TIMEOUT)
    {
        return FIRE_TRANSITION_TO_TRIGGER_STUCK;
    }

    // 3.2 检查摩擦轮卡停
    if (input->gunpowder_current >= GUNPOWDER_STUCK_CURRENT &&
        input->current_time - input->stuck_time > STUCK_TIMEOUT)
    {
        return FIRE_TRANSITION_TO_GUNPOWDER_STUCK;
    }

    // 4. 用户输入处理（普通优先级）
    if (input->is_change_speed)
    {
        return FIRE_TRANSITION_TO_CHANGE_SPEED;
    }

    if (input->is_trigger_pressed && fc->state == FIRE_STATE_READY)
    {
        return FIRE_TRANSITION_TO_RELOAD;
    }

    // 5. 最低优先级：状态恢复检查
    if (!input->is_trigger_pressed &&
        input->current_time - input->reload_time > RELOAD_TIMEOUT &&
        fc->state != FIRE_STATE_TRIGGER_STUCK &&
        fc->state != FIRE_STATE_GUNPOWDER_STUCK)
    {
        return FIRE_TRANSITION_TO_READY;
    }

    return FIRE_TRANSITION_NONE;
}

// 火控主控制函数
static void FireControl(Fire_Control_Output_s *fc,
                        DJI_Motor_Instance_s *trigger,
                        DJI_Motor_Instance_s *gunpowder,
                        int16_t remote_input)
{
    // 1. 收集输入数据
    Fire_Control_Input_s input = {
        .parent_state = main_state.firing_state,
        .current_time = getCurrentTime(),
        .barrel_heat = b2b_rev.barrel_heat,
        .trigger_current = trigger->measure.current,
        .gunpowder_current = gunpowder->measure.current,
        .is_trigger_pressed = (remote_input >= REMOTE_THRESHOLD_HIGH),
        .is_change_speed = (remote_input <= REMOTE_THRESHOLD_LOW)};
    // 2. 检查状态转换
    Fire_State_Transition_e transition = checkFireStateTransition(fc, &input);

    // 3. 执行状态转换
    switch (transition)
    {
    case FIRE_TRANSITION_TO_IDLE:
        fc->state = FIRE_STATE_IDLE;
        fc->target_speed = 0;
        fc->trigger_enable_flag = DJI_DISABLE;
        break;
    case FIRE_TRANSITION_TO_OVERHEAT:
        fc->state = FIRE_STATE_OVERHEAT;
        break;

    case FIRE_TRANSITION_TO_RELOAD:
        fc->state = FIRE_STATE_RELOAD;
        fc->target_angle -= TRIGGER_ANGLE_STEP;
        input.reload_time = input.current_time;
        input.stuck_time = input.current_time;
        break;

    case FIRE_TRANSITION_TO_TRIGGER_STUCK:
        fc->state = FIRE_STATE_TRIGGER_STUCK;
        fc->target_angle += TRIGGER_ANGLE_STEP;
        break;

    case FIRE_TRANSITION_TO_READY:
        fc->state = FIRE_STATE_READY;
        break;

    case FIRE_TRANSITION_TO_CHANGE_SPEED:
        fc->speed_level++;
        if (fc->speed_level > 9)
            fc->speed_level = 0;
        fc->target_speed = fc->explosive_payload[fc->speed_level];
        break;

    case FIRE_TRANSITION_TO_GUNPOWDER_STUCK:
        fc->state = FIRE_STATE_GUNPOWDER_STUCK;
        fc->target_speed = fc->explosive_payload[10];
        break;

    case FIRE_TRANSITION_NONE:
        // 保持当前状态
        break;
    }
}
//--------------------------------------------------------------------------------------------

// 以下为板间通信相关内容

// 初始化板间通信
static void initB2BComm(void)
{
    CAN_Init_Config_s b2b_comm_config = {
        .hcan = &hcan1,
        .tx_id = 0x110,
        .rx_id = 0x220,
        .onCANRevMsg = getB2BCommMsg, // TODO
    };

    b2b_comm = initCANInstance(&b2b_comm_config);
}

// 获取底盘c板数据
static void getB2BCommMsg(CAN_Instance *b2b_comm)
{
    uint8_t *rx_buff;
    union
    {
        uint8_t bullet_speed_u8[4];
        float bullet_speed_f;
    } temp;
    rx_buff = b2b_comm->rx_data;

    b2b_rev.barrel_heat = rx_buff[0] << 8 | rx_buff[1];
    temp.bullet_speed_u8[0] = rx_buff[2];
    temp.bullet_speed_u8[1] = rx_buff[3];
    temp.bullet_speed_u8[2] = rx_buff[4];
    temp.bullet_speed_u8[3] = rx_buff[5];
    b2b_rev.bullet_speed = temp.bullet_speed_f;
    b2b_rev.cup_capacity = rx_buff[6];
    b2b_rev.cap_max_power = rx_buff[7];
}

// 向底盘c板发送数据
static void sendGimbalMsg()
{
    b2b_send.Vx = (int16_t)(remote_ctrl.rc.ch[2]);
    b2b_send.Vy = (int16_t)(remote_ctrl.rc.ch[3]);
    b2b_send.chassis_state = main_state.chassis_state;
    b2b_comm->tx_data[0] = (uint8_t)(b2b_send.Vx >> 8);
    b2b_comm->tx_data[1] = (uint8_t)(b2b_send.Vx & 0xff);
    b2b_comm->tx_data[2] = (uint8_t)(b2b_send.Vy >> 8);
    b2b_comm->tx_data[3] = (uint8_t)(b2b_send.Vy & 0xff);
    b2b_comm->tx_data[4] = b2b_send.chassis_state;
    b2b_comm->tx_data[5] = 0;
    b2b_comm->tx_data[6] = 0;
    b2b_comm->tx_data[7] = 0;
    sendCANMsg(b2b_comm);

    MiniPC_SendPacket.yaw = INS_Info.Yaw_Angle;
    MiniPC_SendPacket.pitch = -INS_Info.Roll_Angle;
    MiniPC_SendPacket.roll = INS_Info.Pitch_Angle;
    MiniPC_SendFrameInfo(&MiniPC_SendPacket);
}
