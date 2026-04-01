//
// Created by RM UI Designer
//

#include "ui_g_Supercap_percent_Group_0.h"

#define FRAME_ID 0
#define GROUP_ID 1
#define START_ID 0
#define OBJ_NUM 1
#define FRAME_OBJ_NUM 1

__attribute__((section (".RAM_D1"))) CAT(ui_, CAT(FRAME_OBJ_NUM, _frame_t)) ui_g_Supercap_percent_Group_0;
ui_interface_number_t *ui_g_Supercap_percent_Group_Supercap_percent = (ui_interface_number_t *)&(ui_g_Supercap_percent_Group_0.data[0]);

void _ui_init_g_Supercap_percent_Group_0() {
    for (int i = 0; i < OBJ_NUM; i++) {
        ui_g_Supercap_percent_Group_0.data[i].figure_name[0] = FRAME_ID;
        ui_g_Supercap_percent_Group_0.data[i].figure_name[1] = GROUP_ID;
        ui_g_Supercap_percent_Group_0.data[i].figure_name[2] = i + START_ID;
        ui_g_Supercap_percent_Group_0.data[i].operate_tpyel = 1;
    }
    for (int i = OBJ_NUM; i < FRAME_OBJ_NUM; i++) {
        ui_g_Supercap_percent_Group_0.data[i].operate_tpyel = 0;
    }

    ui_g_Supercap_percent_Group_Supercap_percent->figure_tpye = 6;
    ui_g_Supercap_percent_Group_Supercap_percent->layer = 0;
    ui_g_Supercap_percent_Group_Supercap_percent->font_size = 30;
    ui_g_Supercap_percent_Group_Supercap_percent->start_x = 1370;
    ui_g_Supercap_percent_Group_Supercap_percent->start_y = 165;
    ui_g_Supercap_percent_Group_Supercap_percent->color = 2;
    ui_g_Supercap_percent_Group_Supercap_percent->number = 100;
    ui_g_Supercap_percent_Group_Supercap_percent->width = 3;


    CAT(ui_proc_, CAT(FRAME_OBJ_NUM, _frame))(&ui_g_Supercap_percent_Group_0);
    SEND_MESSAGE((uint8_t *) &ui_g_Supercap_percent_Group_0, sizeof(ui_g_Supercap_percent_Group_0));
}

void _ui_update_g_Supercap_percent_Group_0() {
    for (int i = 0; i < OBJ_NUM; i++) {
        ui_g_Supercap_percent_Group_0.data[i].operate_tpyel = 2;
    }

    CAT(ui_proc_, CAT(FRAME_OBJ_NUM, _frame))(&ui_g_Supercap_percent_Group_0);
    SEND_MESSAGE((uint8_t *) &ui_g_Supercap_percent_Group_0, sizeof(ui_g_Supercap_percent_Group_0));
}

void _ui_remove_g_Supercap_percent_Group_0() {
    for (int i = 0; i < OBJ_NUM; i++) {
        ui_g_Supercap_percent_Group_0.data[i].operate_tpyel = 3;
    }

    CAT(ui_proc_, CAT(FRAME_OBJ_NUM, _frame))(&ui_g_Supercap_percent_Group_0);
    SEND_MESSAGE((uint8_t *) &ui_g_Supercap_percent_Group_0, sizeof(ui_g_Supercap_percent_Group_0));
}
