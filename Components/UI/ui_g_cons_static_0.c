//
// Created by RM UI Designer
//

#include "ui_g_cons_static_0.h"

#define FRAME_ID 0
#define GROUP_ID 4
#define START_ID 0
#define OBJ_NUM 7
#define FRAME_OBJ_NUM 7

CAT(ui_, CAT(FRAME_OBJ_NUM, _frame_t))
ui_g_cons_static_0;
ui_interface_arc_t *ui_g_cons_static_arc_limit_L_down = (ui_interface_arc_t *)&(ui_g_cons_static_0.data[0]);
ui_interface_arc_t *ui_g_cons_static_arc_limit_L_up = (ui_interface_arc_t *)&(ui_g_cons_static_0.data[1]);
ui_interface_arc_t *ui_g_cons_static_arc_bullet_speed_2 = (ui_interface_arc_t *)&(ui_g_cons_static_0.data[2]);
ui_interface_arc_t *ui_g_cons_static_arc_bullet_speed_m2 = (ui_interface_arc_t *)&(ui_g_cons_static_0.data[3]);
ui_interface_arc_t *ui_g_cons_static_arc_bullet_speed_m1 = (ui_interface_arc_t *)&(ui_g_cons_static_0.data[4]);
ui_interface_arc_t *ui_g_cons_static_arc_bullet_speed_0 = (ui_interface_arc_t *)&(ui_g_cons_static_0.data[5]);
ui_interface_arc_t *ui_g_cons_static_arc_bullet_speed_1 = (ui_interface_arc_t *)&(ui_g_cons_static_0.data[6]);

void _ui_init_g_cons_static_0()
{
    for (int i = 0; i < OBJ_NUM; i++)
    {
        ui_g_cons_static_0.data[i].figure_name[0] = FRAME_ID;
        ui_g_cons_static_0.data[i].figure_name[1] = GROUP_ID;
        ui_g_cons_static_0.data[i].figure_name[2] = i + START_ID;
        ui_g_cons_static_0.data[i].operate_tpyel = 1;
    }
    for (int i = OBJ_NUM; i < FRAME_OBJ_NUM; i++)
    {
        ui_g_cons_static_0.data[i].operate_tpyel = 0;
    }

    ui_g_cons_static_arc_limit_L_down->figure_tpye = 4;
    ui_g_cons_static_arc_limit_L_down->layer = 0;
    ui_g_cons_static_arc_limit_L_down->rx = 400;
    ui_g_cons_static_arc_limit_L_down->ry = 400;
    ui_g_cons_static_arc_limit_L_down->start_x = 960;
    ui_g_cons_static_arc_limit_L_down->start_y = 540;
    ui_g_cons_static_arc_limit_L_down->color = 0;
    ui_g_cons_static_arc_limit_L_down->width = 28;
    ui_g_cons_static_arc_limit_L_down->start_angle = 225;
    ui_g_cons_static_arc_limit_L_down->end_angle = 226;

    ui_g_cons_static_arc_limit_L_up->figure_tpye = 4;
    ui_g_cons_static_arc_limit_L_up->layer = 0;
    ui_g_cons_static_arc_limit_L_up->rx = 400; // 396
    ui_g_cons_static_arc_limit_L_up->ry = 400;
    ui_g_cons_static_arc_limit_L_up->start_x = 960; // 952
    ui_g_cons_static_arc_limit_L_up->start_y = 540; // 532
    ui_g_cons_static_arc_limit_L_up->color = 0;
    ui_g_cons_static_arc_limit_L_up->width = 28;
    ui_g_cons_static_arc_limit_L_up->start_angle = 314;
    ui_g_cons_static_arc_limit_L_up->end_angle = 315;

    ui_g_cons_static_arc_bullet_speed_2->figure_tpye = 4;
    ui_g_cons_static_arc_bullet_speed_2->layer = 0;
    ui_g_cons_static_arc_bullet_speed_2->rx = 382;
    ui_g_cons_static_arc_bullet_speed_2->ry = 388;
    ui_g_cons_static_arc_bullet_speed_2->start_x = 960;
    ui_g_cons_static_arc_bullet_speed_2->start_y = 540;
    ui_g_cons_static_arc_bullet_speed_2->color = 8;
    ui_g_cons_static_arc_bullet_speed_2->width = 16;
    ui_g_cons_static_arc_bullet_speed_2->start_angle = 85;
    ui_g_cons_static_arc_bullet_speed_2->end_angle = 87;

    ui_g_cons_static_arc_bullet_speed_m2->figure_tpye = 4;
    ui_g_cons_static_arc_bullet_speed_m2->layer = 0;
    ui_g_cons_static_arc_bullet_speed_m2->rx = 382;
    ui_g_cons_static_arc_bullet_speed_m2->ry = 388;
    ui_g_cons_static_arc_bullet_speed_m2->start_x = 960;
    ui_g_cons_static_arc_bullet_speed_m2->start_y = 540;
    ui_g_cons_static_arc_bullet_speed_m2->color = 8;
    ui_g_cons_static_arc_bullet_speed_m2->width = 16;
    ui_g_cons_static_arc_bullet_speed_m2->start_angle = 47;
    ui_g_cons_static_arc_bullet_speed_m2->end_angle = 49;

    ui_g_cons_static_arc_bullet_speed_m1->figure_tpye = 4;
    ui_g_cons_static_arc_bullet_speed_m1->layer = 0;
    ui_g_cons_static_arc_bullet_speed_m1->rx = 382;
    ui_g_cons_static_arc_bullet_speed_m1->ry = 388;
    ui_g_cons_static_arc_bullet_speed_m1->start_x = 960;
    ui_g_cons_static_arc_bullet_speed_m1->start_y = 540;
    ui_g_cons_static_arc_bullet_speed_m1->color = 8;
    ui_g_cons_static_arc_bullet_speed_m1->width = 16;
    ui_g_cons_static_arc_bullet_speed_m1->start_angle = 57;
    ui_g_cons_static_arc_bullet_speed_m1->end_angle = 59;

    ui_g_cons_static_arc_bullet_speed_0->figure_tpye = 4;
    ui_g_cons_static_arc_bullet_speed_0->layer = 0;
    ui_g_cons_static_arc_bullet_speed_0->rx = 382;
    ui_g_cons_static_arc_bullet_speed_0->ry = 388;
    ui_g_cons_static_arc_bullet_speed_0->start_x = 960;
    ui_g_cons_static_arc_bullet_speed_0->start_y = 540;
    ui_g_cons_static_arc_bullet_speed_0->color = 8;
    ui_g_cons_static_arc_bullet_speed_0->width = 16;
    ui_g_cons_static_arc_bullet_speed_0->start_angle = 66;
    ui_g_cons_static_arc_bullet_speed_0->end_angle = 68;

    ui_g_cons_static_arc_bullet_speed_1->figure_tpye = 4;
    ui_g_cons_static_arc_bullet_speed_1->layer = 0;
    ui_g_cons_static_arc_bullet_speed_1->rx = 382;
    ui_g_cons_static_arc_bullet_speed_1->ry = 388;
    ui_g_cons_static_arc_bullet_speed_1->start_x = 960;
    ui_g_cons_static_arc_bullet_speed_1->start_y = 540;
    ui_g_cons_static_arc_bullet_speed_1->color = 8;
    ui_g_cons_static_arc_bullet_speed_1->width = 16;
    ui_g_cons_static_arc_bullet_speed_1->start_angle = 76;
    ui_g_cons_static_arc_bullet_speed_1->end_angle = 78;

    CAT(ui_proc_, CAT(FRAME_OBJ_NUM, _frame))
    (&ui_g_cons_static_0);
    SEND_MESSAGE((uint8_t *)&ui_g_cons_static_0, sizeof(ui_g_cons_static_0));
}

void _ui_update_g_cons_static_0()
{
    for (int i = 0; i < OBJ_NUM; i++)
    {
        ui_g_cons_static_0.data[i].operate_tpyel = 2;
    }

    CAT(ui_proc_, CAT(FRAME_OBJ_NUM, _frame))
    (&ui_g_cons_static_0);
    SEND_MESSAGE((uint8_t *)&ui_g_cons_static_0, sizeof(ui_g_cons_static_0));
}

void _ui_remove_g_cons_static_0()
{
    for (int i = 0; i < OBJ_NUM; i++)
    {
        ui_g_cons_static_0.data[i].operate_tpyel = 3;
    }

    CAT(ui_proc_, CAT(FRAME_OBJ_NUM, _frame))
    (&ui_g_cons_static_0);
    SEND_MESSAGE((uint8_t *)&ui_g_cons_static_0, sizeof(ui_g_cons_static_0));
}
