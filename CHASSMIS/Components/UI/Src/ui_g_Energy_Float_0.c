//
// Created by RM UI Designer
//

#include "ui_g_Energy_Float_0.h"

#define FRAME_ID 0
#define GROUP_ID 8
#define START_ID 0
#define OBJ_NUM 1
#define FRAME_OBJ_NUM 1

__attribute__((section (".AXI_SRAM"))) CAT(ui_, CAT(FRAME_OBJ_NUM, _frame_t)) ui_g_Energy_Float_0;
ui_interface_number_t *ui_g_Energy_Float_Energy_Float = (ui_interface_number_t *)&(ui_g_Energy_Float_0.data[0]);

void _ui_init_g_Energy_Float_0() {
    for (int i = 0; i < OBJ_NUM; i++) {
        ui_g_Energy_Float_0.data[i].figure_name[0] = FRAME_ID;
        ui_g_Energy_Float_0.data[i].figure_name[1] = GROUP_ID;
        ui_g_Energy_Float_0.data[i].figure_name[2] = i + START_ID;
        ui_g_Energy_Float_0.data[i].operate_tpyel = 1;
    }
    for (int i = OBJ_NUM; i < FRAME_OBJ_NUM; i++) {
        ui_g_Energy_Float_0.data[i].operate_tpyel = 0;
    }

    ui_g_Energy_Float_Energy_Float->figure_tpye = 5;
    ui_g_Energy_Float_Energy_Float->layer = 0;
    ui_g_Energy_Float_Energy_Float->font_size = 30;
    ui_g_Energy_Float_Energy_Float->start_x = 261;
    ui_g_Energy_Float_Energy_Float->start_y = 555;
    ui_g_Energy_Float_Energy_Float->color = 1;
    ui_g_Energy_Float_Energy_Float->number = 12345;
    ui_g_Energy_Float_Energy_Float->width = 3;


    CAT(ui_proc_, CAT(FRAME_OBJ_NUM, _frame))(&ui_g_Energy_Float_0);
    SEND_MESSAGE((uint8_t *) &ui_g_Energy_Float_0, sizeof(ui_g_Energy_Float_0));
}

void _ui_update_g_Energy_Float_0() {
    for (int i = 0; i < OBJ_NUM; i++) {
        ui_g_Energy_Float_0.data[i].operate_tpyel = 2;
    }

    CAT(ui_proc_, CAT(FRAME_OBJ_NUM, _frame))(&ui_g_Energy_Float_0);
    SEND_MESSAGE((uint8_t *) &ui_g_Energy_Float_0, sizeof(ui_g_Energy_Float_0));
}

void _ui_remove_g_Energy_Float_0() {
    for (int i = 0; i < OBJ_NUM; i++) {
        ui_g_Energy_Float_0.data[i].operate_tpyel = 3;
    }

    CAT(ui_proc_, CAT(FRAME_OBJ_NUM, _frame))(&ui_g_Energy_Float_0);
    SEND_MESSAGE((uint8_t *) &ui_g_Energy_Float_0, sizeof(ui_g_Energy_Float_0));
}
