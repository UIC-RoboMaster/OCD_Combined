//
// Created by RM UI Designer
//

#include "ui_g_Leg_L_0.h"

#define FRAME_ID 0
#define GROUP_ID 7
#define START_ID 0
#define OBJ_NUM 5
#define FRAME_OBJ_NUM 5

__attribute__((section (".AXI_SRAM"))) CAT(ui_, CAT(FRAME_OBJ_NUM, _frame_t)) ui_g_Leg_L_0;
ui_interface_line_t *ui_g_Leg_L_L5 = (ui_interface_line_t *)&(ui_g_Leg_L_0.data[0]);
ui_interface_line_t *ui_g_Leg_L_L1 = (ui_interface_line_t *)&(ui_g_Leg_L_0.data[1]);
ui_interface_line_t *ui_g_Leg_L_L4 = (ui_interface_line_t *)&(ui_g_Leg_L_0.data[2]);
ui_interface_line_t *ui_g_Leg_L_L3 = (ui_interface_line_t *)&(ui_g_Leg_L_0.data[3]);
ui_interface_line_t *ui_g_Leg_L_L2 = (ui_interface_line_t *)&(ui_g_Leg_L_0.data[4]);

void _ui_init_g_Leg_L_0() {
    for (int i = 0; i < OBJ_NUM; i++) {
        ui_g_Leg_L_0.data[i].figure_name[0] = FRAME_ID;
        ui_g_Leg_L_0.data[i].figure_name[1] = GROUP_ID;
        ui_g_Leg_L_0.data[i].figure_name[2] = i + START_ID;
        ui_g_Leg_L_0.data[i].operate_tpyel = 1;
    }
    for (int i = OBJ_NUM; i < FRAME_OBJ_NUM; i++) {
        ui_g_Leg_L_0.data[i].operate_tpyel = 0;
    }

    ui_g_Leg_L_L5->figure_tpye = 0;
    ui_g_Leg_L_L5->layer = 0;
    ui_g_Leg_L_L5->start_x = 1534;
    ui_g_Leg_L_L5->start_y = 487;
    ui_g_Leg_L_L5->end_x = 1615;
    ui_g_Leg_L_L5->end_y = 487;
    ui_g_Leg_L_L5->color = 3;
    ui_g_Leg_L_L5->width = 3;

    ui_g_Leg_L_L1->figure_tpye = 0;
    ui_g_Leg_L_L1->layer = 0;
    ui_g_Leg_L_L1->start_x = 1488;
    ui_g_Leg_L_L1->start_y = 406;
    ui_g_Leg_L_L1->end_x = 1538;
    ui_g_Leg_L_L1->end_y = 488;
    ui_g_Leg_L_L1->color = 3;
    ui_g_Leg_L_L1->width = 3;

    ui_g_Leg_L_L4->figure_tpye = 0;
    ui_g_Leg_L_L4->layer = 0;
    ui_g_Leg_L_L4->start_x = 1664;
    ui_g_Leg_L_L4->start_y = 408;
    ui_g_Leg_L_L4->end_x = 1615;
    ui_g_Leg_L_L4->end_y = 489;
    ui_g_Leg_L_L4->color = 3;
    ui_g_Leg_L_L4->width = 3;

    ui_g_Leg_L_L3->figure_tpye = 0;
    ui_g_Leg_L_L3->layer = 0;
    ui_g_Leg_L_L3->start_x = 1562;
    ui_g_Leg_L_L3->start_y = 312;
    ui_g_Leg_L_L3->end_x = 1664;
    ui_g_Leg_L_L3->end_y = 408;
    ui_g_Leg_L_L3->color = 3;
    ui_g_Leg_L_L3->width = 3;

    ui_g_Leg_L_L2->figure_tpye = 0;
    ui_g_Leg_L_L2->layer = 0;
    ui_g_Leg_L_L2->start_x = 1601;
    ui_g_Leg_L_L2->start_y = 311;
    ui_g_Leg_L_L2->end_x = 1488;
    ui_g_Leg_L_L2->end_y = 406;
    ui_g_Leg_L_L2->color = 3;
    ui_g_Leg_L_L2->width = 3;


    CAT(ui_proc_, CAT(FRAME_OBJ_NUM, _frame))(&ui_g_Leg_L_0);
    SEND_MESSAGE((uint8_t *) &ui_g_Leg_L_0, sizeof(ui_g_Leg_L_0));
}

void _ui_update_g_Leg_L_0() {
    for (int i = 0; i < OBJ_NUM; i++) {
        ui_g_Leg_L_0.data[i].operate_tpyel = 2;
    }

    CAT(ui_proc_, CAT(FRAME_OBJ_NUM, _frame))(&ui_g_Leg_L_0);
    SEND_MESSAGE((uint8_t *) &ui_g_Leg_L_0, sizeof(ui_g_Leg_L_0));
}

void _ui_remove_g_Leg_L_0() {
    for (int i = 0; i < OBJ_NUM; i++) {
        ui_g_Leg_L_0.data[i].operate_tpyel = 3;
    }

    CAT(ui_proc_, CAT(FRAME_OBJ_NUM, _frame))(&ui_g_Leg_L_0);
    SEND_MESSAGE((uint8_t *) &ui_g_Leg_L_0, sizeof(ui_g_Leg_L_0));
}
