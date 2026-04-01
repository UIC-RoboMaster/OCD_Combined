//
// Created by RM UI Designer
//

#include "ui_g_dynamic_key_0.h"

#define FRAME_ID 0
#define GROUP_ID 1
#define START_ID 0
#define OBJ_NUM 2
#define FRAME_OBJ_NUM 2

CAT(ui_, CAT(FRAME_OBJ_NUM, _frame_t))
ui_g_dynamic_key_0;
ui_interface_line_t *ui_g_dynamic_key_flag_supercup = (ui_interface_line_t *)&(ui_g_dynamic_key_0.data[0]);
ui_interface_arc_t *ui_g_dynamic_key_arc_bullet_speed_key = (ui_interface_arc_t *)&(ui_g_dynamic_key_0.data[1]);

void _ui_init_g_dynamic_key_0()
{
    for (int i = 0; i < OBJ_NUM; i++)
    {
        ui_g_dynamic_key_0.data[i].figure_name[0] = FRAME_ID;
        ui_g_dynamic_key_0.data[i].figure_name[1] = GROUP_ID;
        ui_g_dynamic_key_0.data[i].figure_name[2] = i + START_ID;
        ui_g_dynamic_key_0.data[i].operate_tpyel = 1;
    }
    for (int i = OBJ_NUM; i < FRAME_OBJ_NUM; i++)
    {
        ui_g_dynamic_key_0.data[i].operate_tpyel = 0;
    }

    ui_g_dynamic_key_flag_supercup->figure_tpye = 0;
    ui_g_dynamic_key_flag_supercup->layer = 0;
    ui_g_dynamic_key_flag_supercup->start_x = 594;
    ui_g_dynamic_key_flag_supercup->start_y = 532;
    ui_g_dynamic_key_flag_supercup->end_x = 570;
    ui_g_dynamic_key_flag_supercup->end_y = 532;
    ui_g_dynamic_key_flag_supercup->color = 4;
    ui_g_dynamic_key_flag_supercup->width = 16;

    ui_g_dynamic_key_arc_bullet_speed_key->figure_tpye = 4;
    ui_g_dynamic_key_arc_bullet_speed_key->layer = 0;
    ui_g_dynamic_key_arc_bullet_speed_key->rx = 360;
    ui_g_dynamic_key_arc_bullet_speed_key->ry = 366;
    ui_g_dynamic_key_arc_bullet_speed_key->start_x = 960;
    ui_g_dynamic_key_arc_bullet_speed_key->start_y = 540;
    ui_g_dynamic_key_arc_bullet_speed_key->color = 3;
    ui_g_dynamic_key_arc_bullet_speed_key->width = 18;
    ui_g_dynamic_key_arc_bullet_speed_key->start_angle = 66;
    ui_g_dynamic_key_arc_bullet_speed_key->end_angle = 68;

    CAT(ui_proc_, CAT(FRAME_OBJ_NUM, _frame))
    (&ui_g_dynamic_key_0);
    SEND_MESSAGE((uint8_t *)&ui_g_dynamic_key_0, sizeof(ui_g_dynamic_key_0));
}

void _ui_update_g_dynamic_key_0()
{
    for (int i = 0; i < OBJ_NUM; i++)
    {
        ui_g_dynamic_key_0.data[i].operate_tpyel = 2;
    }

    CAT(ui_proc_, CAT(FRAME_OBJ_NUM, _frame))
    (&ui_g_dynamic_key_0);
    SEND_MESSAGE((uint8_t *)&ui_g_dynamic_key_0, sizeof(ui_g_dynamic_key_0));
}

void _ui_remove_g_dynamic_key_0()
{
    for (int i = 0; i < OBJ_NUM; i++)
    {
        ui_g_dynamic_key_0.data[i].operate_tpyel = 3;
    }

    CAT(ui_proc_, CAT(FRAME_OBJ_NUM, _frame))
    (&ui_g_dynamic_key_0);
    SEND_MESSAGE((uint8_t *)&ui_g_dynamic_key_0, sizeof(ui_g_dynamic_key_0));
}
