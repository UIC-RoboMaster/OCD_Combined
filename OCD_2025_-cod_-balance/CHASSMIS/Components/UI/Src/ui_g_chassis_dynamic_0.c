//
// Created by RM UI Designer
//

#include "ui_g_chassis_dynamic_0.h"

#define FRAME_ID 0
#define GROUP_ID 10
#define START_ID 0
#define OBJ_NUM 5
#define FRAME_OBJ_NUM 5

__attribute__((section (".AXI_SRAM")))  CAT(ui_, CAT(FRAME_OBJ_NUM, _frame_t))
ui_g_chassis_dynamic_0;
ui_interface_arc_t *ui_g_chassis_dynamic_arc_positive_direction = (ui_interface_arc_t *)&(ui_g_chassis_dynamic_0.data[1]);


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


    ui_g_chassis_dynamic_arc_positive_direction->figure_tpye = 4;
    ui_g_chassis_dynamic_arc_positive_direction->layer = 1;
    ui_g_chassis_dynamic_arc_positive_direction->rx = 79;
    ui_g_chassis_dynamic_arc_positive_direction->ry = 79;
    ui_g_chassis_dynamic_arc_positive_direction->start_x = 960;
    ui_g_chassis_dynamic_arc_positive_direction->start_y = 540;
    ui_g_chassis_dynamic_arc_positive_direction->color = 6;
    ui_g_chassis_dynamic_arc_positive_direction->width = 10;
    ui_g_chassis_dynamic_arc_positive_direction->start_angle = 160;
    ui_g_chassis_dynamic_arc_positive_direction->end_angle = 200;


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
