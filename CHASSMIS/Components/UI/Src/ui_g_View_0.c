//
// Created by RM UI Designer
//

#include "ui_g_View_0.h"

#define FRAME_ID 0
#define GROUP_ID 3
#define START_ID 0
#define OBJ_NUM 5
#define FRAME_OBJ_NUM 5

__attribute__((section (".AXI_SRAM"))) CAT(ui_, CAT(FRAME_OBJ_NUM, _frame_t)) ui_g_View_0;
ui_interface_rect_t *ui_g_View_View_Rect = (ui_interface_rect_t *)&(ui_g_View_0.data[0]);
ui_interface_line_t *ui_g_View_View_Line_L = (ui_interface_line_t *)&(ui_g_View_0.data[1]);
ui_interface_line_t *ui_g_View_View_Line_R = (ui_interface_line_t *)&(ui_g_View_0.data[2]);
ui_interface_round_t *ui_g_View_Viwe_Shoot = (ui_interface_round_t *)&(ui_g_View_0.data[3]);
ui_interface_line_t *ui_g_View_CAP_Rect_ALL = (ui_interface_line_t *)&(ui_g_View_0.data[4]);

void _ui_init_g_View_0() {
    for (int i = 0; i < OBJ_NUM; i++) {
        ui_g_View_0.data[i].figure_name[0] = FRAME_ID;
        ui_g_View_0.data[i].figure_name[1] = GROUP_ID;
        ui_g_View_0.data[i].figure_name[2] = i + START_ID;
        ui_g_View_0.data[i].operate_tpyel = 1;
    }
    for (int i = OBJ_NUM; i < FRAME_OBJ_NUM; i++) {
        ui_g_View_0.data[i].operate_tpyel = 0;
    }

    ui_g_View_View_Rect->figure_tpye = 1;
    ui_g_View_View_Rect->layer = 0;
    ui_g_View_View_Rect->start_x = 735;
    ui_g_View_View_Rect->start_y = 311;
    ui_g_View_View_Rect->color = 5;
    ui_g_View_View_Rect->width = 2;
    ui_g_View_View_Rect->end_x = 1203;
    ui_g_View_View_Rect->end_y = 779;

    ui_g_View_View_Line_L->figure_tpye = 0;
    ui_g_View_View_Line_L->layer = 0;
    ui_g_View_View_Line_L->start_x = 622;
    ui_g_View_View_Line_L->start_y = 129;
    ui_g_View_View_Line_L->end_x = 785;
    ui_g_View_View_Line_L->end_y = 505;
    ui_g_View_View_Line_L->color = 6;
    ui_g_View_View_Line_L->width = 3;

    ui_g_View_View_Line_R->figure_tpye = 0;
    ui_g_View_View_Line_R->layer = 0;
    ui_g_View_View_Line_R->start_x = 1290;
    ui_g_View_View_Line_R->start_y = 134;
    ui_g_View_View_Line_R->end_x = 1098;
    ui_g_View_View_Line_R->end_y = 507;
    ui_g_View_View_Line_R->color = 6;
    ui_g_View_View_Line_R->width = 3;

    ui_g_View_Viwe_Shoot->figure_tpye = 2;
    ui_g_View_Viwe_Shoot->layer = 0;
    ui_g_View_Viwe_Shoot->r = 0;
    ui_g_View_Viwe_Shoot->start_x = 0;
    ui_g_View_Viwe_Shoot->start_y = 0;
    ui_g_View_Viwe_Shoot->color = 4;
    ui_g_View_Viwe_Shoot->width = 13;

    ui_g_View_CAP_Rect_ALL->figure_tpye = 0;
    ui_g_View_CAP_Rect_ALL->layer = 0;
    ui_g_View_CAP_Rect_ALL->start_x = 666;
    ui_g_View_CAP_Rect_ALL->start_y = 105;
    ui_g_View_CAP_Rect_ALL->end_x = 1199;
    ui_g_View_CAP_Rect_ALL->end_y = 105;
    ui_g_View_CAP_Rect_ALL->color = 1;
    ui_g_View_CAP_Rect_ALL->width = 57;


    CAT(ui_proc_, CAT(FRAME_OBJ_NUM, _frame))(&ui_g_View_0);
    SEND_MESSAGE((uint8_t *) &ui_g_View_0, sizeof(ui_g_View_0));
}

void _ui_update_g_View_0() {
    for (int i = 0; i < OBJ_NUM; i++) {
        ui_g_View_0.data[i].operate_tpyel = 2;
    }

    CAT(ui_proc_, CAT(FRAME_OBJ_NUM, _frame))(&ui_g_View_0);
    SEND_MESSAGE((uint8_t *) &ui_g_View_0, sizeof(ui_g_View_0));
}

void _ui_remove_g_View_0() {
    for (int i = 0; i < OBJ_NUM; i++) {
        ui_g_View_0.data[i].operate_tpyel = 3;
    }

    CAT(ui_proc_, CAT(FRAME_OBJ_NUM, _frame))(&ui_g_View_0);
    SEND_MESSAGE((uint8_t *) &ui_g_View_0, sizeof(ui_g_View_0));
}
