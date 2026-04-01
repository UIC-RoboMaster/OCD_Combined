#include "Comm.h"
#include "ui.h"
#include "remote_control.h"
#include "Chassis_Task.h"

Comm_Typedef_Info Comm_Info;
UI_DataTypedef UI_Data[4][2];
static void Rotate_Init(ui_interface_line_t *line, UI_DataTypedef UI_Data[2]);
static void rotate_point(UI_DataTypedef UI_Data, uint32_t center_x, uint32_t center_y, float angle_deg, uint32_t *new_x, uint32_t *new_y);
static void Round_Move(UI_DataTypedef UI_Data[2], float angle_deg, ui_interface_line_t *line,
                       uint32_t center_x, uint32_t center_y);
static void Comm();
static void Mode_Com();
static void UI_Init();
static void UI_update();
TickType_t Comm_Task_SysTick;
TickType_t Init_Systick;
TickType_t Update_Systick;
TickType_t Comm_SysTick;

void Comm_Task(void const *argument)
{
  /* USER CODE BEGIN Comm_Task */

  /* Infinite loop */
  for (;;)
  {

    Comm_Task_SysTick = osKernelSysTick();
    Comm();
    Mode_Com();
    UI_Init();
    UI_update();

    osDelay(1);
  }
  /* USER CODE END Comm_Task */
}

TickType_t Init_Systick = 0;
TickType_t Update_Systick = 0;

static inline float normalize_angle(float degrees)
{
  degrees = fmodf(degrees, 360.0f);
  return (degrees < 0) ? degrees + 360.0f : degrees;
}

static void Rotate_Init(ui_interface_line_t *line, UI_DataTypedef UI_Data[2])
{
  UI_Data[0].orig_x = line->start_x;
  UI_Data[0].orig_y = line->start_y;
  UI_Data[1].orig_x = line->end_x;
  UI_Data[1].orig_y = line->end_y;
}

static void rotate_point(UI_DataTypedef UI_Data, uint32_t center_x, uint32_t center_y, float angle_deg, uint32_t *new_x, uint32_t *new_y)
{
  const float dx = (float)UI_Data.orig_x - center_x;
  const float dy = (float)UI_Data.orig_y - center_y;

  const float radius = hypotf(dx, dy);
  const float theta_deg = normalize_angle(
      atan2f(dy, dx) * RadiansToDegrees + angle_deg);

  const float theta_rad = theta_deg * DegreesToRadians;
  *new_x = (uint32_t)roundf(center_x + radius * cosf(theta_rad));
  *new_y = (uint32_t)roundf(center_y + radius * sinf(theta_rad));
}

void Round_Move(UI_DataTypedef UI_Data[2], float angle_deg, ui_interface_line_t *line,
                uint32_t center_x, uint32_t center_y)
{
  if (!line)
    return;

  uint32_t new_sx, new_sy, new_ex, new_ey;

  rotate_point(UI_Data[0], center_x, center_y,
               angle_deg, &new_sx, &new_sy);

  rotate_point(UI_Data[1], center_x, center_y,
               angle_deg, &new_ex, &new_ey);

  line->start_x = new_sx;
  line->start_y = new_sy;
  line->end_x = new_ex;
  line->end_y = new_ey;
}

bool Init_Flag = 0;
static void UI_Init()
{
  ui_self_id = Referee_System_Info.robot_status.robot_id;
  if (remote_ctrl.key.set.B == 1)
  {

    if (Comm_Task_SysTick % 500 == 0)
    {
      ui_init_g_Supercap_Group();
      Init_Systick = Comm_Task_SysTick;
    }
    else if (Comm_Task_SysTick == Init_Systick + 50)
    {
      ui_init_g_Supercap_percent_Group();
    }
    else if (Comm_Task_SysTick == Init_Systick + 100)
    {
      ui_init_g_Gimbal_Group();
    }
    else if (Comm_Task_SysTick == Init_Systick + 150)
    {
      ui_init_g_Shoot_Group();
    }
    else if (Comm_Task_SysTick == Init_Systick + 200)
    {
      ui_init_g_Chassis();
    }
    else if (Comm_Task_SysTick == Init_Systick + 250)
    {
      ui_init_g_Mode_Group();
    }
    else if (Comm_Task_SysTick == Init_Systick + 300)
    {
      ui_init_g_Aim_Group();
    }

    else if (Comm_Task_SysTick == Init_Systick + 350)
    {
      ui_init_g_Direction_Group();

      Rotate_Init(ui_g_Direction_Group_Line_1, UI_Data[0]);
      Rotate_Init(ui_g_Direction_Group_Line_2, UI_Data[1]);
      Rotate_Init(ui_g_Direction_Group_Line_3, UI_Data[2]);
      Rotate_Init(ui_g_Direction_Group_Line_4, UI_Data[3]);
    }
    else if (Comm_Task_SysTick == Init_Systick + 400)
    {

      ui_init_g_RunLine_Group();
    }
    else if (Comm_Task_SysTick == Init_Systick + 450)
    {
      Init_Systick = 0;
    }
  }
  else
  {

    Init_Systick = 0;
  }
}

static void UI_update()
{

  if (remote_ctrl.key.set.B != 1)
  {

    if (Comm_Task_SysTick % 100 == 0 && Update_Systick == 0)
    {
      ui_g_Supercap_Group_Supercap_Energy->end_x = (uint16_t)(1352 - 752 * (100.f - Chassis_Info.Supercap.Cap_Percent) * 0.01f);
      if (Chassis_Info.Supercap.Cap_Percent >= 60)
        ui_g_Supercap_Group_Supercap_Energy->color = 2;
      else if (Chassis_Info.Supercap.Cap_Percent < 60 && Chassis_Info.Supercap.Cap_Percent >= 30)
        ui_g_Supercap_Group_Supercap_Energy->color = 1;
      else if (Chassis_Info.Supercap.Cap_Percent < 30)
        ui_g_Supercap_Group_Supercap_Energy->color = 4;

      ui_update_g_Supercap_Group();
      Update_Systick = Comm_Task_SysTick;
    }
    else if (Comm_Task_SysTick == Update_Systick + 30)
    {

      ui_g_Supercap_percent_Group_Supercap_percent->number = (int32_t)(Chassis_Info.Supercap.Cap_Percent);
      if (Chassis_Info.Supercap.Supercap_Flag == false)
        ui_g_Supercap_percent_Group_Supercap_percent->color = 4;
      else
        ui_g_Supercap_percent_Group_Supercap_percent->color = 2;
      ui_update_g_Supercap_percent_Group();
    }
    else if (Comm_Task_SysTick == Update_Systick + 60)
    {

      if (Chassis_Info.Tune_Flag != false)
      {
        if (Comm_Info.Chassis_Mode == Chassis_Follow)
          ui_g_Mode_Group_Chassis_Mode->color = 2;
        else if (Comm_Info.Chassis_Mode == Chassis_Spin)
          ui_g_Mode_Group_Chassis_Mode->color = 1;
      }
      else
      {
        ui_g_Mode_Group_Chassis_Mode->color = 4;
      }
if(Comm_Info.Aim_Mode==true)
	ui_g_Mode_Group_Vision_Rect->color = 4;
else
	ui_g_Mode_Group_Vision_Rect->color = 7;
      if (Comm_Info.Big_Buff_Flag == true)
        ui_g_Mode_Group_Shoot_Mode->color = 4;
      else if (Comm_Info.Small_Buff_Flag == true)
        ui_g_Mode_Group_Shoot_Mode->color = 5;
      else
        ui_g_Mode_Group_Shoot_Mode->color = 7;

      ui_update_g_Mode_Group();
    }
    else if (Comm_Task_SysTick == Update_Systick + 90)
    {
      float Err;
      Err = Chassis_Info.MidAngle - Chassis_Info.Last_MidAngle;
      Round_Move(UI_Data[0], Chassis_Info.MidAngle - Chassis_Info.TextAngle, ui_g_Direction_Group_Line_1, 955, 533);
      Round_Move(UI_Data[1], Chassis_Info.MidAngle - Chassis_Info.TextAngle, ui_g_Direction_Group_Line_2, 955, 533);
      Round_Move(UI_Data[2], Chassis_Info.MidAngle - Chassis_Info.TextAngle, ui_g_Direction_Group_Line_3, 955, 533);
      Round_Move(UI_Data[3], Chassis_Info.MidAngle - Chassis_Info.TextAngle, ui_g_Direction_Group_Line_4, 955, 533);
      ui_update_g_Direction_Group();
    }
    else if (Comm_Task_SysTick == Update_Systick + 120)
    {
      Update_Systick = 0;
    }
  }
  else
  {
    Update_Systick = 0;
  }
}

void Mode_Com()
{

  static bool Ctrl_Flag = 0;
  if (remote_ctrl.key.set.CTRL == 1 && Ctrl_Flag == 0)
  {
    if (Chassis_Info.Supercap.Supercap_Flag == false)
    {
      Chassis_Info.Supercap.Supercap_Flag = true;
    }
    else if (Chassis_Info.Supercap.Supercap_Flag != false)
    {
      Chassis_Info.Supercap.Supercap_Flag = false;
    }
    Ctrl_Flag = 1;
  }
  else if (remote_ctrl.key.set.CTRL == 0)
    Ctrl_Flag = 0;
	
	

  static bool G_Flag = 0;
  if (remote_ctrl.key.set.G == 1 && G_Flag == 0)
  {
    if (Chassis_Info.TextAngle % 2 == 1)
    {
      Chassis_Info.TextAngle += 45.f;
    }
    else if (Chassis_Info.TextAngle % 2 != 1)
    {
      Chassis_Info.TextAngle -= 45.f;
    }
    G_Flag = 1;
  }
  else if (remote_ctrl.key.set.G == 0)
    G_Flag = 0;

  if (Referee_System_Info.game_status.stage_remain_time <= 240.f)
    Comm_Info.Dafu_Mode = 1;
  else
    Comm_Info.Dafu_Mode = 0;

  if ((Referee_System_Info.game_status.stage_remain_time < 415 && Referee_System_Info.game_status.stage_remain_time > 385) || (Referee_System_Info.game_status.stage_remain_time < 330 && Referee_System_Info.game_status.stage_remain_time > 300))
  {

    Comm_Info.Small_Buff_Flag = 1;
    Comm_Info.Big_Buff_Flag = 0;
  }
  else if ((Referee_System_Info.game_status.stage_remain_time < 240 && Referee_System_Info.game_status.stage_remain_time > 210) || (Referee_System_Info.game_status.stage_remain_time < 165 && Referee_System_Info.game_status.stage_remain_time > 135) || (Referee_System_Info.game_status.stage_remain_time < 90 && Referee_System_Info.game_status.stage_remain_time > 60))
  {

    Comm_Info.Big_Buff_Flag = 1;
    Comm_Info.Small_Buff_Flag = 0;
  }
  else
  {

    Comm_Info.Small_Buff_Flag = 0;
    Comm_Info.Big_Buff_Flag = 0;
  }

  static int16_t V_Flag = 0;
  if (remote_ctrl.key.set.V == 1 && V_Flag <= 1000)
  {
    V_Flag++;
    HAL_NVIC_SystemReset();
  }
  else
    V_Flag = 0;
}

void Comm(void)
{

  FDCAN1_TxFrame.Header.Identifier = 0x200;
  FDCAN1_TxFrame.Data[0] = (uint8_t)(Chassis_Info.Output.Wheelrpm[FL] >> 8);
  FDCAN1_TxFrame.Data[1] = (uint8_t)(Chassis_Info.Output.Wheelrpm[FL]);
  FDCAN1_TxFrame.Data[2] = (uint8_t)(Chassis_Info.Output.Wheelrpm[FB] >> 8);
  FDCAN1_TxFrame.Data[3] = (uint8_t)(Chassis_Info.Output.Wheelrpm[FB]);
  FDCAN1_TxFrame.Data[4] = (uint8_t)(Chassis_Info.Output.Wheelrpm[RB] >> 8);
  FDCAN1_TxFrame.Data[5] = (uint8_t)(Chassis_Info.Output.Wheelrpm[RB]);
  FDCAN1_TxFrame.Data[6] = (uint8_t)(Chassis_Info.Output.Wheelrpm[RL] >> 8);
  FDCAN1_TxFrame.Data[7] = (uint8_t)(Chassis_Info.Output.Wheelrpm[RL]);
  User_FDCAN_AddMessageToTxFifoQ(&FDCAN1_TxFrame);

  FDCAN3_TxFrame.Header.Identifier = 0x200;
  FDCAN3_TxFrame.Data[0] = (uint8_t)(Chassis_Info.Output.Angle[FL] >> 8);
  FDCAN3_TxFrame.Data[1] = (uint8_t)(Chassis_Info.Output.Angle[FL]);
  FDCAN3_TxFrame.Data[2] = (uint8_t)(Chassis_Info.Output.Angle[FB] >> 8);
  FDCAN3_TxFrame.Data[3] = (uint8_t)(Chassis_Info.Output.Angle[FB]);
  FDCAN3_TxFrame.Data[4] = (uint8_t)(Chassis_Info.Output.Angle[RB] >> 8);
  FDCAN3_TxFrame.Data[5] = (uint8_t)(Chassis_Info.Output.Angle[RB]);
  FDCAN3_TxFrame.Data[6] = (uint8_t)(Chassis_Info.Output.Angle[RL] >> 8);
  FDCAN3_TxFrame.Data[7] = (uint8_t)(Chassis_Info.Output.Angle[RL]);
  User_FDCAN_AddMessageToTxFifoQ(&FDCAN3_TxFrame);

  FDCAN3_TxFrame.Header.Identifier = 0x311;

  FDCAN3_TxFrame.Data[0] = (uint8_t)((int16_t)(Referee_System_Info.robot_status.chassis_power_limit) >> 8);
  FDCAN3_TxFrame.Data[1] = (uint8_t)(Referee_System_Info.robot_status.chassis_power_limit);
  FDCAN3_TxFrame.Data[2] = (uint8_t)(Referee_System_Info.power_heat_data.buffer_energy >> 8);
  FDCAN3_TxFrame.Data[3] = (uint8_t)(Referee_System_Info.power_heat_data.buffer_energy);
  FDCAN3_TxFrame.Data[4] = Chassis_Info.Supercap.Supercap_Flag;
  FDCAN3_TxFrame.Data[5] = (uint8_t)Chassis_Info.Power_Max;
  FDCAN3_TxFrame.Data[6] = (uint8_t)Referee_System_Info.game_status.game_progress;
  User_FDCAN_AddMessageToTxFifoQ(&FDCAN3_TxFrame);

  FDCAN2_TxFrame.Header.Identifier = 0x210;
  FDCAN2_TxFrame.Data[0] = (uint8_t)(Referee_System_Info.power_heat_data.shooter_17mm_1_barrel_heat / 5.f);
  FDCAN2_TxFrame.Data[1] = (uint8_t)(Referee_System_Info.robot_status.shooter_barrel_heat_limit / 5.f);
  FDCAN2_TxFrame.Data[2] = (uint8_t)(Comm_Info.Dafu_Mode << 2) | (uint8_t)(Comm_Info.Chassis_Lost << 1) | (uint8_t)(Comm_Info.Gimbal_Lost);
  FDCAN2_TxFrame.Data[3] = ((uint8_t)(Referee_System_Info.robot_status.shooter_barrel_cooling_value / 5.f));
  Comm_Info.Shoot.Speed = Referee_System_Info.shoot_data.initial_speed;
  FDCAN2_TxFrame.Data[4] = (Comm_Info.Shoot.initial_speed[0]);
  FDCAN2_TxFrame.Data[5] = (Comm_Info.Shoot.initial_speed[1]);
  FDCAN2_TxFrame.Data[6] = (Comm_Info.Shoot.initial_speed[2]);
  FDCAN2_TxFrame.Data[7] = (Comm_Info.Shoot.initial_speed[3]);

  User_FDCAN_AddMessageToTxFifoQ(&FDCAN2_TxFrame);
}
