//
// Created by RM UI Designer
//

#include "ui_g_Supercap_Group_0.h"

#define FRAME_ID 0
#define GROUP_ID 0
#define START_ID 0
#define OBJ_NUM 2
#define FRAME_OBJ_NUM 2

__attribute__((section (".RAM_D1"))) CAT(ui_, CAT(FRAME_OBJ_NUM, _frame_t)) ui_g_Supercap_Group_0;
ui_interface_rect_t *ui_g_Supercap_Group_Supercap_Rect = (ui_interface_rect_t *)&(ui_g_Supercap_Group_0.data[0]);
ui_interface_line_t *ui_g_Supercap_Group_Supercap_Energy = (ui_interface_line_t *)&(ui_g_Supercap_Group_0.data[1]);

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
    ui_g_Supercap_Group_Supercap_Rect->start_x = 599;
    ui_g_Supercap_Group_Supercap_Rect->start_y = 122;
    ui_g_Supercap_Group_Supercap_Rect->color = 6;
    ui_g_Supercap_Group_Supercap_Rect->width = 7;
    ui_g_Supercap_Group_Supercap_Rect->end_x = 1355;
    ui_g_Supercap_Group_Supercap_Rect->end_y = 172;



		
		
    ui_g_Supercap_Group_Supercap_Energy->figure_tpye = 0;
    ui_g_Supercap_Group_Supercap_Energy->layer = 0;
    ui_g_Supercap_Group_Supercap_Energy->start_x = 600;
    ui_g_Supercap_Group_Supercap_Energy->start_y = 147;
    ui_g_Supercap_Group_Supercap_Energy->end_x = 1352;
    ui_g_Supercap_Group_Supercap_Energy->end_y = 147;
    ui_g_Supercap_Group_Supercap_Energy->color = 2;
    ui_g_Supercap_Group_Supercap_Energy->width = 46;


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
