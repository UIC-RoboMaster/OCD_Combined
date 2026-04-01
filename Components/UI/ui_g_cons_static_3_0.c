//
// Created by RM UI Designer
//

#include "ui_interface.h"

#define FRAME_ID 0
#define GROUP_ID 8
#define START_ID 0
#define OBJ_NUM 2
#define FRAME_OBJ_NUM 2

CAT(ui_, CAT(FRAME_OBJ_NUM, _frame_t))
ui_g_cons_static_3_0;
ui_interface_line_t *ui_g_cons_static_3_line_aim_yaw = (ui_interface_line_t *)&(ui_g_cons_static_3_0.data[0]);
ui_interface_line_t *ui_g_cons_static_3_line_aim_pitch = (ui_interface_line_t *)&(ui_g_cons_static_3_0.data[1]);
// ui_interface_round_t *ui_g_cons_static_3_round_deployment_boom = (ui_interface_round_t*)&(ui_g_cons_static_3_0.data[2]);

void _ui_init_g_cons_static_3_0()
{
    for (int i = 0; i < OBJ_NUM; i++)
    {
        ui_g_cons_static_3_0.data[i].figure_name[0] = FRAME_ID;
        ui_g_cons_static_3_0.data[i].figure_name[1] = GROUP_ID;
        ui_g_cons_static_3_0.data[i].figure_name[2] = i + START_ID;
        ui_g_cons_static_3_0.data[i].operate_tpyel = 1;
    }
    for (int i = OBJ_NUM; i < FRAME_OBJ_NUM; i++)
    {
        ui_g_cons_static_3_0.data[i].operate_tpyel = 0;
    }

    ui_g_cons_static_3_line_aim_yaw->figure_tpye = 0;
    ui_g_cons_static_3_line_aim_yaw->operate_tpyel = 1;
    ui_g_cons_static_3_line_aim_yaw->layer = 1;
    ui_g_cons_static_3_line_aim_yaw->color = 2;
    ui_g_cons_static_3_line_aim_yaw->start_x = 960;
    ui_g_cons_static_3_line_aim_yaw->start_y = 430;
    ui_g_cons_static_3_line_aim_yaw->width = 2;
    ui_g_cons_static_3_line_aim_yaw->end_x = 960;
    ui_g_cons_static_3_line_aim_yaw->end_y = 650;

    ui_g_cons_static_3_line_aim_pitch->figure_tpye = 0;
    ui_g_cons_static_3_line_aim_pitch->operate_tpyel = 1;
    ui_g_cons_static_3_line_aim_pitch->layer = 1;
    ui_g_cons_static_3_line_aim_pitch->color = 2;
    ui_g_cons_static_3_line_aim_pitch->start_x = 930;
    ui_g_cons_static_3_line_aim_pitch->start_y = 475;
    ui_g_cons_static_3_line_aim_pitch->width = 2;
    ui_g_cons_static_3_line_aim_pitch->end_x = 990;
    ui_g_cons_static_3_line_aim_pitch->end_y = 475;

    // ui_g_cons_static_3_round_deployment_boom->figure_tpye = 2;
    // ui_g_cons_static_3_round_deployment_boom->operate_tpyel = 1;
    // ui_g_cons_static_3_round_deployment_boom->layer = 0;
    // ui_g_cons_static_3_round_deployment_boom->color = 0;
    // ui_g_cons_static_3_round_deployment_boom->start_x = 960;
    // ui_g_cons_static_3_round_deployment_boom->start_y = 200;
    // ui_g_cons_static_3_round_deployment_boom->width = 30;
    // ui_g_cons_static_3_round_deployment_boom->r = 15;

    CAT(ui_proc_, CAT(FRAME_OBJ_NUM, _frame))
    (&ui_g_cons_static_3_0);
    SEND_MESSAGE((uint8_t *)&ui_g_cons_static_3_0, sizeof(ui_g_cons_static_3_0));
}

void _ui_update_g_cons_static_3_0()
{
    for (int i = 0; i < OBJ_NUM; i++)
    {
        ui_g_cons_static_3_0.data[i].operate_tpyel = 2;
    }

    CAT(ui_proc_, CAT(FRAME_OBJ_NUM, _frame))
    (&ui_g_cons_static_3_0);
    SEND_MESSAGE((uint8_t *)&ui_g_cons_static_3_0, sizeof(ui_g_cons_static_3_0));
}

void _ui_remove_g_cons_static_3_0()
{
    for (int i = 0; i < OBJ_NUM; i++)
    {
        ui_g_cons_static_3_0.data[i].operate_tpyel = 3;
    }

    CAT(ui_proc_, CAT(FRAME_OBJ_NUM, _frame))
    (&ui_g_cons_static_3_0);
    SEND_MESSAGE((uint8_t *)&ui_g_cons_static_3_0, sizeof(ui_g_cons_static_3_0));
}
