//
// Created by RM UI Designer
//

#include "ui_g_chassis_dynamic_0.h"

#define FRAME_ID 0
#define GROUP_ID 7
#define START_ID 0
#define OBJ_NUM 1
#define FRAME_OBJ_NUM 1

__attribute__((section (".RAM_D1"))) CAT(ui_, CAT(FRAME_OBJ_NUM, _frame_t))
ui_g_chassis_dynamic_0;
//ui_interface_arc_t *ui_g_chassis_dynamic_arc_scup_percent = (ui_interface_arc_t *)&(ui_g_chassis_dynamic_0.data[0]);
ui_interface_arc_t *ui_g_chassis_dynamic_arc_positive_direction = (ui_interface_arc_t *)&(ui_g_chassis_dynamic_0.data[0]);
//ui_interface_number_t *ui_g_chassis_dynamic_num_scup_percent = (ui_interface_number_t *)&(ui_g_chassis_dynamic_0.data[2]);
//ui_interface_arc_t *ui_g_chassis_dynamic_arc_power_percent = (ui_interface_arc_t *)&(ui_g_chassis_dynamic_0.data[3]);
//ui_interface_number_t *ui_g_chassis_dynamic_num_power_percent = (ui_interface_number_t *)&(ui_g_chassis_dynamic_0.data[4]);

void _ui_init_g_chassis_dynamic_0()
{
    for (int i = 0; i < OBJ_NUM; i++)
    {
        ui_g_chassis_dynamic_0.data[i].figure_name[0] = FRAME_ID;
        ui_g_chassis_dynamic_0.data[i].figure_name[1] = GROUP_ID;
        ui_g_chassis_dynamic_0.data[i].figure_name[2] = i + START_ID;
        ui_g_chassis_dynamic_0.data[i].operate_tpyel = 1;
    }
    for (int i = OBJ_NUM; i < FRAME_OBJ_NUM; i++)
    {
        ui_g_chassis_dynamic_0.data[i].operate_tpyel = 0;
    }

//    ui_g_chassis_dynamic_arc_scup_percent->figure_tpye = 4;
//    ui_g_chassis_dynamic_arc_scup_percent->layer = 1;
//    ui_g_chassis_dynamic_arc_scup_percent->rx = 382;
//    ui_g_chassis_dynamic_arc_scup_percent->ry = 388;
//    ui_g_chassis_dynamic_arc_scup_percent->start_x = 960;
//    ui_g_chassis_dynamic_arc_scup_percent->start_y = 540;
//    ui_g_chassis_dynamic_arc_scup_percent->color = 2;
//    ui_g_chassis_dynamic_arc_scup_percent->width = 16;
//    ui_g_chassis_dynamic_arc_scup_percent->start_angle = 229; // 227
//    ui_g_chassis_dynamic_arc_scup_percent->end_angle = 267;   // 267

    ui_g_chassis_dynamic_arc_positive_direction->figure_tpye = 4;
    ui_g_chassis_dynamic_arc_positive_direction->layer = 1;
    ui_g_chassis_dynamic_arc_positive_direction->rx = 95;
    ui_g_chassis_dynamic_arc_positive_direction->ry = 95;
    ui_g_chassis_dynamic_arc_positive_direction->start_x = 960;
    ui_g_chassis_dynamic_arc_positive_direction->start_y = 540;
    ui_g_chassis_dynamic_arc_positive_direction->color = 6;
    ui_g_chassis_dynamic_arc_positive_direction->width = 10;
    ui_g_chassis_dynamic_arc_positive_direction->start_angle = 160;
    ui_g_chassis_dynamic_arc_positive_direction->end_angle = 200;

//    ui_g_chassis_dynamic_num_scup_percent->figure_tpye = 5;
//    ui_g_chassis_dynamic_num_scup_percent->layer = 1;
//    ui_g_chassis_dynamic_num_scup_percent->font_size = 20;
//    ui_g_chassis_dynamic_num_scup_percent->start_x = 630;
//    ui_g_chassis_dynamic_num_scup_percent->start_y = 240;
//    ui_g_chassis_dynamic_num_scup_percent->color = 8;
//    ui_g_chassis_dynamic_num_scup_percent->number = 12345;
//    ui_g_chassis_dynamic_num_scup_percent->width = 2;

//    ui_g_chassis_dynamic_arc_power_percent->figure_tpye = 4;
//    ui_g_chassis_dynamic_arc_power_percent->layer = 1;
//    ui_g_chassis_dynamic_arc_power_percent->rx = 382;
//    ui_g_chassis_dynamic_arc_power_percent->ry = 388;
//    ui_g_chassis_dynamic_arc_power_percent->start_x = 960;
//    ui_g_chassis_dynamic_arc_power_percent->start_y = 540;
//    ui_g_chassis_dynamic_arc_power_percent->color = 1;
//    ui_g_chassis_dynamic_arc_power_percent->width = 16;
//    ui_g_chassis_dynamic_arc_power_percent->start_angle = 93;
//    ui_g_chassis_dynamic_arc_power_percent->end_angle = 131;

//    ui_g_chassis_dynamic_num_power_percent->figure_tpye = 5;
//    ui_g_chassis_dynamic_num_power_percent->layer = 1;
//    ui_g_chassis_dynamic_num_power_percent->font_size = 20;
//    ui_g_chassis_dynamic_num_power_percent->start_x = 1230;
//    ui_g_chassis_dynamic_num_power_percent->start_y = 240;
//    ui_g_chassis_dynamic_num_power_percent->color = 8;
//    ui_g_chassis_dynamic_num_power_percent->number = 12345;
//    ui_g_chassis_dynamic_num_power_percent->width = 2;

    CAT(ui_proc_, CAT(FRAME_OBJ_NUM, _frame))
    (&ui_g_chassis_dynamic_0);
    SEND_MESSAGE((uint8_t *)&ui_g_chassis_dynamic_0, sizeof(ui_g_chassis_dynamic_0));
}

void _ui_update_g_chassis_dynamic_0()
{
    for (int i = 0; i < OBJ_NUM; i++)
    {
        ui_g_chassis_dynamic_0.data[i].operate_tpyel = 2;
    }

    CAT(ui_proc_, CAT(FRAME_OBJ_NUM, _frame))
    (&ui_g_chassis_dynamic_0);
    SEND_MESSAGE((uint8_t *)&ui_g_chassis_dynamic_0, sizeof(ui_g_chassis_dynamic_0));
}

void _ui_remove_g_chassis_dynamic_0()
{
    for (int i = 0; i < OBJ_NUM; i++)
    {
        ui_g_chassis_dynamic_0.data[i].operate_tpyel = 3;
    }

    CAT(ui_proc_, CAT(FRAME_OBJ_NUM, _frame))
    (&ui_g_chassis_dynamic_0);
    SEND_MESSAGE((uint8_t *)&ui_g_chassis_dynamic_0, sizeof(ui_g_chassis_dynamic_0));
}
