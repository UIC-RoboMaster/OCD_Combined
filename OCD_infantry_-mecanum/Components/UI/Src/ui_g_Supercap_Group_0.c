//
// Created by RM UI Designer
//

#include "ui_g_Supercap_Group_0.h"

#define FRAME_ID 0
#define GROUP_ID 3
#define START_ID 0
#define OBJ_NUM 7
#define FRAME_OBJ_NUM 7
//float start_x = 1415;
//float start_y = 150;
float start_x = 571;
float start_y = 176;
float end_x = 1388;
float end_y = 154;

CAT(ui_, CAT(FRAME_OBJ_NUM, _frame_t)) ui_g_Supercap_Group_0;
ui_interface_rect_t *ui_g_Supercap_Group_Supercap_Rect = (ui_interface_rect_t *)&(ui_g_Supercap_Group_0.data[0]);
ui_interface_line_t *ui_g_Supercap_Group_Supercap_Energy = (ui_interface_line_t *)&(ui_g_Supercap_Group_0.data[1]);
ui_interface_round_t *ui_g_Supercap_Group_Spin = (ui_interface_round_t *)&(ui_g_Supercap_Group_0.data[2]);
ui_interface_round_t *ui_g_Supercap_Group_SHOOT = (ui_interface_round_t *)&(ui_g_Supercap_Group_0.data[3]);
ui_interface_rect_t *ui_g_Supercap_Group_Vision = (ui_interface_rect_t *)&(ui_g_Supercap_Group_0.data[4]);

ui_interface_number_t *ui_g_Supercap_Group_Sup_Number = (ui_interface_number_t *)&(ui_g_Supercap_Group_0.data[5]);
ui_interface_line_t *ui_g_Supercap_Group_NewLine = (ui_interface_line_t *)&(ui_g_Supercap_Group_0.data[6]);


void _ui_init_g_Supercap_Group_0() {
    for (int i = 0; i < OBJ_NUM; i++) {
        ui_g_Supercap_Group_0.data[i].figure_name[0] = FRAME_ID;
        ui_g_Supercap_Group_0.data[i].figure_name[1] = GROUP_ID;
        ui_g_Supercap_Group_0.data[i].figure_name[2] = i + START_ID;
        ui_g_Supercap_Group_0.data[i].operate_tpyel = 1;
    }
    for (int i = OBJ_NUM; i < FRAME_OBJ_NUM; i++) {
        ui_g_Supercap_Group_0.data[i].operate_tpyel = 0;
    }

    ui_g_Supercap_Group_Supercap_Rect->figure_tpye = 1;
    ui_g_Supercap_Group_Supercap_Rect->layer = 0;
    ui_g_Supercap_Group_Supercap_Rect->start_x = 579;
    ui_g_Supercap_Group_Supercap_Rect->start_y = 130;
    ui_g_Supercap_Group_Supercap_Rect->color = 6;
    ui_g_Supercap_Group_Supercap_Rect->width = 5;
    ui_g_Supercap_Group_Supercap_Rect->end_x = 1287;
    ui_g_Supercap_Group_Supercap_Rect->end_y = 180;

    ui_g_Supercap_Group_Supercap_Energy->figure_tpye = 0;
    ui_g_Supercap_Group_Supercap_Energy->layer = 0;
    ui_g_Supercap_Group_Supercap_Energy->start_x = 580;
    ui_g_Supercap_Group_Supercap_Energy->start_y = 154;
    ui_g_Supercap_Group_Supercap_Energy->end_x = 1290;
    ui_g_Supercap_Group_Supercap_Energy->end_y = 155;
    ui_g_Supercap_Group_Supercap_Energy->color = 2;
    ui_g_Supercap_Group_Supercap_Energy->width = 46;

    ui_g_Supercap_Group_Spin->figure_tpye = 2;
    ui_g_Supercap_Group_Spin->layer = 0;
    ui_g_Supercap_Group_Spin->r = 27;
    ui_g_Supercap_Group_Spin->start_x = 214;
    ui_g_Supercap_Group_Spin->start_y = 784;
    ui_g_Supercap_Group_Spin->color = 7;
    ui_g_Supercap_Group_Spin->width = 7;

    ui_g_Supercap_Group_SHOOT->figure_tpye = 2;
    ui_g_Supercap_Group_SHOOT->layer = 0;
    ui_g_Supercap_Group_SHOOT->r = 27;
    ui_g_Supercap_Group_SHOOT->start_x = 212;
    ui_g_Supercap_Group_SHOOT->start_y = 676;
    ui_g_Supercap_Group_SHOOT->color = 7;
    ui_g_Supercap_Group_SHOOT->width = 7;

    ui_g_Supercap_Group_Vision->figure_tpye = 1;
    ui_g_Supercap_Group_Vision->layer = 0;
    ui_g_Supercap_Group_Vision->start_x = 650;
    ui_g_Supercap_Group_Vision->start_y = 182;
    ui_g_Supercap_Group_Vision->color = 0;
    ui_g_Supercap_Group_Vision->width = 3;
    ui_g_Supercap_Group_Vision->end_x = 1270;
    ui_g_Supercap_Group_Vision->end_y = 730;

    ui_g_Supercap_Group_Sup_Number->figure_tpye = 6;
    ui_g_Supercap_Group_Sup_Number->layer = 0;
    ui_g_Supercap_Group_Sup_Number->font_size = 40;
    ui_g_Supercap_Group_Sup_Number->start_x = 1312;
    ui_g_Supercap_Group_Sup_Number->start_y = 177;
    ui_g_Supercap_Group_Sup_Number->color = 2;
    ui_g_Supercap_Group_Sup_Number->number = 100;
    ui_g_Supercap_Group_Sup_Number->width = 4;

    ui_g_Supercap_Group_NewLine->figure_tpye = 0;
    ui_g_Supercap_Group_NewLine->layer = 0;
    ui_g_Supercap_Group_NewLine->start_x = 929;
    ui_g_Supercap_Group_NewLine->start_y = 538;
    ui_g_Supercap_Group_NewLine->end_x = 979;
    ui_g_Supercap_Group_NewLine->end_y = 538;
    ui_g_Supercap_Group_NewLine->color = 0;
    ui_g_Supercap_Group_NewLine->width = 1;

    CAT(ui_proc_, CAT(FRAME_OBJ_NUM, _frame))(&ui_g_Supercap_Group_0);
    SEND_MESSAGE((uint8_t *) &ui_g_Supercap_Group_0, sizeof(ui_g_Supercap_Group_0));
}

void _ui_update_g_Supercap_Group_0() {
    for (int i = 0; i < OBJ_NUM; i++) {
        ui_g_Supercap_Group_0.data[i].operate_tpyel = 2;
    }

    CAT(ui_proc_, CAT(FRAME_OBJ_NUM, _frame))(&ui_g_Supercap_Group_0);
    SEND_MESSAGE((uint8_t *) &ui_g_Supercap_Group_0, sizeof(ui_g_Supercap_Group_0));
}

void _ui_remove_g_Supercap_Group_0() {
    for (int i = 0; i < OBJ_NUM; i++) {
        ui_g_Supercap_Group_0.data[i].operate_tpyel = 3;
    }

    CAT(ui_proc_, CAT(FRAME_OBJ_NUM, _frame))(&ui_g_Supercap_Group_0);
    SEND_MESSAGE((uint8_t *) &ui_g_Supercap_Group_0, sizeof(ui_g_Supercap_Group_0));
}
