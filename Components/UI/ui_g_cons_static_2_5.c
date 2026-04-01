//
// Created by RM UI Designer
//

#include "ui_g_cons_static_2_5.h"

#define FRAME_ID 0
#define GROUP_ID 4
#define START_ID 5
#define OBJ_NUM 2
#define FRAME_OBJ_NUM 2

CAT(ui_, CAT(FRAME_OBJ_NUM, _frame_t))
ui_g_cons_static_2_5;
ui_interface_arc_t *ui_g_cons_static_2_arc_limit_R_down = (ui_interface_arc_t *)&(ui_g_cons_static_2_5.data[0]);
ui_interface_arc_t *ui_g_cons_static_2_arc_limit_R_up = (ui_interface_arc_t *)&(ui_g_cons_static_2_5.data[1]);

void _ui_init_g_cons_static_2_5()
{
    for (int i = 0; i < OBJ_NUM; i++)
    {
        ui_g_cons_static_2_5.data[i].figure_name[0] = FRAME_ID;
        ui_g_cons_static_2_5.data[i].figure_name[1] = GROUP_ID;
        ui_g_cons_static_2_5.data[i].figure_name[2] = i + START_ID;
        ui_g_cons_static_2_5.data[i].operate_tpyel = 1;
    }
    for (int i = OBJ_NUM; i < FRAME_OBJ_NUM; i++)
    {
        ui_g_cons_static_2_5.data[i].operate_tpyel = 0;
    }

    ui_g_cons_static_2_arc_limit_R_down->figure_tpye = 4;
    ui_g_cons_static_2_arc_limit_R_down->layer = 1;
    ui_g_cons_static_2_arc_limit_R_down->rx = 400;
    ui_g_cons_static_2_arc_limit_R_down->ry = 400;
    ui_g_cons_static_2_arc_limit_R_down->start_x = 960;
    ui_g_cons_static_2_arc_limit_R_down->start_y = 540;
    ui_g_cons_static_2_arc_limit_R_down->color = 0;
    ui_g_cons_static_2_arc_limit_R_down->width = 28;
    ui_g_cons_static_2_arc_limit_R_down->start_angle = 134;
    ui_g_cons_static_2_arc_limit_R_down->end_angle = 135;

    ui_g_cons_static_2_arc_limit_R_up->figure_tpye = 4;
    ui_g_cons_static_2_arc_limit_R_up->layer = 1;
    ui_g_cons_static_2_arc_limit_R_up->rx = 400;
    ui_g_cons_static_2_arc_limit_R_up->ry = 400;
    ui_g_cons_static_2_arc_limit_R_up->start_x = 960;
    ui_g_cons_static_2_arc_limit_R_up->start_y = 540;
    ui_g_cons_static_2_arc_limit_R_up->color = 0;
    ui_g_cons_static_2_arc_limit_R_up->width = 28;
    ui_g_cons_static_2_arc_limit_R_up->start_angle = 45;
    ui_g_cons_static_2_arc_limit_R_up->end_angle = 46;

    CAT(ui_proc_, CAT(FRAME_OBJ_NUM, _frame))
    (&ui_g_cons_static_2_5);
    SEND_MESSAGE((uint8_t *)&ui_g_cons_static_2_5, sizeof(ui_g_cons_static_2_5));
}

void _ui_update_g_cons_static_2_5()
{
    for (int i = 0; i < OBJ_NUM; i++)
    {
        ui_g_cons_static_2_5.data[i].operate_tpyel = 2;
    }

    CAT(ui_proc_, CAT(FRAME_OBJ_NUM, _frame))
    (&ui_g_cons_static_2_5);
    SEND_MESSAGE((uint8_t *)&ui_g_cons_static_2_5, sizeof(ui_g_cons_static_2_5));
}

void _ui_remove_g_cons_static_2_5()
{
    for (int i = 0; i < OBJ_NUM; i++)
    {
        ui_g_cons_static_2_5.data[i].operate_tpyel = 3;
    }

    CAT(ui_proc_, CAT(FRAME_OBJ_NUM, _frame))
    (&ui_g_cons_static_2_5);
    SEND_MESSAGE((uint8_t *)&ui_g_cons_static_2_5, sizeof(ui_g_cons_static_2_5));
}
