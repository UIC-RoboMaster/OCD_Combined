//
// Created by RM UI Designer
//

#include "ui_g_gimbal_dynamic_0.h"

#define FRAME_ID 0
#define GROUP_ID 3
#define START_ID 0
#define OBJ_NUM 2
#define FRAME_OBJ_NUM 2

CAT(ui_, CAT(FRAME_OBJ_NUM, _frame_t)) ui_g_gimbal_dynamic_0;
ui_interface_arc_t *ui_g_gimbal_dynamic_arc_gimbal_pitch = (ui_interface_arc_t *)&(ui_g_gimbal_dynamic_0.data[0]);
ui_interface_number_t *ui_g_gimbal_dynamic_num_gimbal_pitch = (ui_interface_number_t *)&(ui_g_gimbal_dynamic_0.data[1]);

void _ui_init_g_gimbal_dynamic_0() {
    for (int i = 0; i < OBJ_NUM; i++) {
        ui_g_gimbal_dynamic_0.data[i].figure_name[0] = FRAME_ID;
        ui_g_gimbal_dynamic_0.data[i].figure_name[1] = GROUP_ID;
        ui_g_gimbal_dynamic_0.data[i].figure_name[2] = i + START_ID;
        ui_g_gimbal_dynamic_0.data[i].operate_tpyel = 1;
    }
    for (int i = OBJ_NUM; i < FRAME_OBJ_NUM; i++) {
        ui_g_gimbal_dynamic_0.data[i].operate_tpyel = 0;
    }

    ui_g_gimbal_dynamic_arc_gimbal_pitch->figure_tpye = 4;
    ui_g_gimbal_dynamic_arc_gimbal_pitch->layer = 0;
    ui_g_gimbal_dynamic_arc_gimbal_pitch->rx = 386;
    ui_g_gimbal_dynamic_arc_gimbal_pitch->ry = 392;
    ui_g_gimbal_dynamic_arc_gimbal_pitch->start_x = 960;
    ui_g_gimbal_dynamic_arc_gimbal_pitch->start_y = 540;
    ui_g_gimbal_dynamic_arc_gimbal_pitch->color = 3;
    ui_g_gimbal_dynamic_arc_gimbal_pitch->width = 8;
    ui_g_gimbal_dynamic_arc_gimbal_pitch->start_angle = 273;//273
    ui_g_gimbal_dynamic_arc_gimbal_pitch->end_angle = 313;//313

    ui_g_gimbal_dynamic_num_gimbal_pitch->figure_tpye = 5;
    ui_g_gimbal_dynamic_num_gimbal_pitch->layer = 0;
    ui_g_gimbal_dynamic_num_gimbal_pitch->font_size = 20;
    ui_g_gimbal_dynamic_num_gimbal_pitch->start_x = 630;
    ui_g_gimbal_dynamic_num_gimbal_pitch->start_y = 864;
    ui_g_gimbal_dynamic_num_gimbal_pitch->color = 8;
    ui_g_gimbal_dynamic_num_gimbal_pitch->number = 12345;
    ui_g_gimbal_dynamic_num_gimbal_pitch->width = 2;


    CAT(ui_proc_, CAT(FRAME_OBJ_NUM, _frame))(&ui_g_gimbal_dynamic_0);
    SEND_MESSAGE((uint8_t *) &ui_g_gimbal_dynamic_0, sizeof(ui_g_gimbal_dynamic_0));
}

void _ui_update_g_gimbal_dynamic_0() {
    for (int i = 0; i < OBJ_NUM; i++) {
        ui_g_gimbal_dynamic_0.data[i].operate_tpyel = 2;
    }

    CAT(ui_proc_, CAT(FRAME_OBJ_NUM, _frame))(&ui_g_gimbal_dynamic_0);
    SEND_MESSAGE((uint8_t *) &ui_g_gimbal_dynamic_0, sizeof(ui_g_gimbal_dynamic_0));
}

void _ui_remove_g_gimbal_dynamic_0() {
    for (int i = 0; i < OBJ_NUM; i++) {
        ui_g_gimbal_dynamic_0.data[i].operate_tpyel = 3;
    }

    CAT(ui_proc_, CAT(FRAME_OBJ_NUM, _frame))(&ui_g_gimbal_dynamic_0);
    SEND_MESSAGE((uint8_t *) &ui_g_gimbal_dynamic_0, sizeof(ui_g_gimbal_dynamic_0));
}
