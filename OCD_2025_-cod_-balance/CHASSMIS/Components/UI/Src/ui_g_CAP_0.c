//
// Created by RM UI Designer
//

#include "ui_g_CAP_0.h"

#define FRAME_ID 0
#define GROUP_ID 0
#define START_ID 0
#define OBJ_NUM 5
#define FRAME_OBJ_NUM 5

__attribute__((section (".AXI_SRAM"))) CAT(ui_, CAT(FRAME_OBJ_NUM, _frame_t)) ui_g_CAP_0;
ui_interface_rect_t *ui_g_CAP_CAP_Rect = (ui_interface_rect_t *)&(ui_g_CAP_0.data[0]);
ui_interface_round_t *ui_g_CAP_Spin_Flag = (ui_interface_round_t *)&(ui_g_CAP_0.data[1]);
ui_interface_round_t *ui_g_CAP_Super_Cap_Flag = (ui_interface_round_t *)&(ui_g_CAP_0.data[2]);
ui_interface_number_t *ui_g_CAP_CAP_Number = (ui_interface_number_t *)&(ui_g_CAP_0.data[3]);
ui_interface_round_t *ui_g_CAP_SHOOT_Flag = (ui_interface_round_t *)&(ui_g_CAP_0.data[4]);

void _ui_init_g_CAP_0() {
    for (int i = 0; i < OBJ_NUM; i++) {
        ui_g_CAP_0.data[i].figure_name[0] = FRAME_ID;
        ui_g_CAP_0.data[i].figure_name[1] = GROUP_ID;
        ui_g_CAP_0.data[i].figure_name[2] = i + START_ID;
        ui_g_CAP_0.data[i].operate_tpyel = 1;
    }
    for (int i = OBJ_NUM; i < FRAME_OBJ_NUM; i++) {
        ui_g_CAP_0.data[i].operate_tpyel = 0;
    }

    ui_g_CAP_CAP_Rect->figure_tpye = 1;
    ui_g_CAP_CAP_Rect->layer = 0;
    ui_g_CAP_CAP_Rect->start_x = 665;
    ui_g_CAP_CAP_Rect->start_y = 75;
    ui_g_CAP_CAP_Rect->color = 1;
    ui_g_CAP_CAP_Rect->width = 2;
    ui_g_CAP_CAP_Rect->end_x = 1198;
    ui_g_CAP_CAP_Rect->end_y = 131;

    ui_g_CAP_Spin_Flag->figure_tpye = 2;
    ui_g_CAP_Spin_Flag->layer = 0;
    ui_g_CAP_Spin_Flag->r = 30;
    ui_g_CAP_Spin_Flag->start_x = 0;
    ui_g_CAP_Spin_Flag->start_y = 0;
    ui_g_CAP_Spin_Flag->color = 3;
    ui_g_CAP_Spin_Flag->width = 0;

    ui_g_CAP_Super_Cap_Flag->figure_tpye = 2;
    ui_g_CAP_Super_Cap_Flag->layer = 5;
    ui_g_CAP_Super_Cap_Flag->r = 30;
    ui_g_CAP_Super_Cap_Flag->start_x = 323;
    ui_g_CAP_Super_Cap_Flag->start_y = 673;
    ui_g_CAP_Super_Cap_Flag->color = 3;
    ui_g_CAP_Super_Cap_Flag->width = 7;

    ui_g_CAP_CAP_Number->figure_tpye = 6;
    ui_g_CAP_CAP_Number->layer = 0;
    ui_g_CAP_CAP_Number->font_size = 30;
    ui_g_CAP_CAP_Number->start_x = 1224;
    ui_g_CAP_CAP_Number->start_y = 136;
    ui_g_CAP_CAP_Number->color = 1;
    ui_g_CAP_CAP_Number->number = 100;
    ui_g_CAP_CAP_Number->width = 3;

    ui_g_CAP_SHOOT_Flag->figure_tpye = 2;
    ui_g_CAP_SHOOT_Flag->layer = 0;
    ui_g_CAP_SHOOT_Flag->r = 30;
    ui_g_CAP_SHOOT_Flag->start_x = 324;
    ui_g_CAP_SHOOT_Flag->start_y = 603;
    ui_g_CAP_SHOOT_Flag->color = 3;
    ui_g_CAP_SHOOT_Flag->width = 7;


    CAT(ui_proc_, CAT(FRAME_OBJ_NUM, _frame))(&ui_g_CAP_0);
    SEND_MESSAGE((uint8_t *) &ui_g_CAP_0, sizeof(ui_g_CAP_0));
}

void _ui_update_g_CAP_0() {
    for (int i = 0; i < OBJ_NUM; i++) {
        ui_g_CAP_0.data[i].operate_tpyel = 2;
    }

    CAT(ui_proc_, CAT(FRAME_OBJ_NUM, _frame))(&ui_g_CAP_0);
    SEND_MESSAGE((uint8_t *) &ui_g_CAP_0, sizeof(ui_g_CAP_0));
}

void _ui_remove_g_CAP_0() {
    for (int i = 0; i < OBJ_NUM; i++) {
        ui_g_CAP_0.data[i].operate_tpyel = 3;
    }

    CAT(ui_proc_, CAT(FRAME_OBJ_NUM, _frame))(&ui_g_CAP_0);
    SEND_MESSAGE((uint8_t *) &ui_g_CAP_0, sizeof(ui_g_CAP_0));
}
