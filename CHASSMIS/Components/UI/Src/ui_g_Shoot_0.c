//
// Created by RM UI Designer
//

#include "ui_g_Shoot_0.h"

#define FRAME_ID 0
#define GROUP_ID 12
#define START_ID 0
#define OBJ_NUM 5
#define FRAME_OBJ_NUM 5

__attribute__((section (".AXI_SRAM"))) CAT(ui_, CAT(FRAME_OBJ_NUM, _frame_t)) ui_g_Shoot_0;
ui_interface_line_t *ui_g_Shoot_Shoot_line1 = (ui_interface_line_t *)&(ui_g_Shoot_0.data[0]);
ui_interface_line_t *ui_g_Shoot_Shoot_line_2 = (ui_interface_line_t *)&(ui_g_Shoot_0.data[1]);
ui_interface_line_t *ui_g_Shoot_Shoot_Line3 = (ui_interface_line_t *)&(ui_g_Shoot_0.data[2]);
ui_interface_round_t *ui_g_Shoot_CHASSMIS_TEXT_Flag = (ui_interface_round_t *)&(ui_g_Shoot_0.data[3]);
ui_interface_line_t *ui_g_Shoot_Shoot_Line_4 = (ui_interface_line_t *)&(ui_g_Shoot_0.data[4]);

void _ui_init_g_Shoot_0() {
    for (int i = 0; i < OBJ_NUM; i++) {
        ui_g_Shoot_0.data[i].figure_name[0] = FRAME_ID;
        ui_g_Shoot_0.data[i].figure_name[1] = GROUP_ID;
        ui_g_Shoot_0.data[i].figure_name[2] = i + START_ID;
        ui_g_Shoot_0.data[i].operate_tpyel = 1;
    }
    for (int i = OBJ_NUM; i < FRAME_OBJ_NUM; i++) {
        ui_g_Shoot_0.data[i].operate_tpyel = 0;
    }

    ui_g_Shoot_Shoot_line1->figure_tpye = 0;
    ui_g_Shoot_Shoot_line1->layer = 0;
    ui_g_Shoot_Shoot_line1->start_x = 964;
    ui_g_Shoot_Shoot_line1->start_y = 136;
    ui_g_Shoot_Shoot_line1->end_x = 964;
    ui_g_Shoot_Shoot_line1->end_y = 541;
    ui_g_Shoot_Shoot_line1->color = 6;
    ui_g_Shoot_Shoot_line1->width = 3;

    ui_g_Shoot_Shoot_line_2->figure_tpye = 0;
    ui_g_Shoot_Shoot_line_2->layer = 0;
    ui_g_Shoot_Shoot_line_2->start_x = 937;
    ui_g_Shoot_Shoot_line_2->start_y = 461;
    ui_g_Shoot_Shoot_line_2->end_x = 990;
    ui_g_Shoot_Shoot_line_2->end_y = 461;
    ui_g_Shoot_Shoot_line_2->color = 6;
    ui_g_Shoot_Shoot_line_2->width = 3;

    ui_g_Shoot_Shoot_Line3->figure_tpye = 0;
    ui_g_Shoot_Shoot_Line3->layer = 0;
    ui_g_Shoot_Shoot_Line3->start_x = 898;
    ui_g_Shoot_Shoot_Line3->start_y = 482;
    ui_g_Shoot_Shoot_Line3->end_x = 1036;
    ui_g_Shoot_Shoot_Line3->end_y = 482;
    ui_g_Shoot_Shoot_Line3->color = 6;
    ui_g_Shoot_Shoot_Line3->width = 3;

    ui_g_Shoot_CHASSMIS_TEXT_Flag->figure_tpye = 2;
    ui_g_Shoot_CHASSMIS_TEXT_Flag->layer = 0;
    ui_g_Shoot_CHASSMIS_TEXT_Flag->r = 30;
    ui_g_Shoot_CHASSMIS_TEXT_Flag->start_x = 325;
    ui_g_Shoot_CHASSMIS_TEXT_Flag->start_y = 753;
    ui_g_Shoot_CHASSMIS_TEXT_Flag->color = 0;
    ui_g_Shoot_CHASSMIS_TEXT_Flag->width = 7;

    ui_g_Shoot_Shoot_Line_4->figure_tpye = 0;
    ui_g_Shoot_Shoot_Line_4->layer = 0;
    ui_g_Shoot_Shoot_Line_4->start_x = 886;
    ui_g_Shoot_Shoot_Line_4->start_y = 472;
    ui_g_Shoot_Shoot_Line_4->end_x = 1043;
    ui_g_Shoot_Shoot_Line_4->end_y = 472;
    ui_g_Shoot_Shoot_Line_4->color = 6;
    ui_g_Shoot_Shoot_Line_4->width = 3;


    CAT(ui_proc_, CAT(FRAME_OBJ_NUM, _frame))(&ui_g_Shoot_0);
    SEND_MESSAGE((uint8_t *) &ui_g_Shoot_0, sizeof(ui_g_Shoot_0));
}

void _ui_update_g_Shoot_0() {
    for (int i = 0; i < OBJ_NUM; i++) {
        ui_g_Shoot_0.data[i].operate_tpyel = 2;
    }

    CAT(ui_proc_, CAT(FRAME_OBJ_NUM, _frame))(&ui_g_Shoot_0);
    SEND_MESSAGE((uint8_t *) &ui_g_Shoot_0, sizeof(ui_g_Shoot_0));
}

void _ui_remove_g_Shoot_0() {
    for (int i = 0; i < OBJ_NUM; i++) {
        ui_g_Shoot_0.data[i].operate_tpyel = 3;
    }

    CAT(ui_proc_, CAT(FRAME_OBJ_NUM, _frame))(&ui_g_Shoot_0);
    SEND_MESSAGE((uint8_t *) &ui_g_Shoot_0, sizeof(ui_g_Shoot_0));
}
