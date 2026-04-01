//
// Created by RM UI Designer
// Static Edition
//

#include <string.h>

#include "ui_interface.h"

#define FRAME_ID 0
#define GROUP_ID 8
#define START_ID 0
#define OBJ_NUM 5
#define FRAME_OBJ_NUM 5

__attribute__((section (".RAM_D1"))) ui_5_frame_t ui_g_Direction_Group_0;

ui_interface_line_t *ui_g_Direction_Group_Line_2 = (ui_interface_line_t*)&(ui_g_Direction_Group_0.data[0]);
ui_interface_line_t *ui_g_Direction_Group_Line_3 = (ui_interface_line_t*)&(ui_g_Direction_Group_0.data[1]);
ui_interface_line_t *ui_g_Direction_Group_Line_4 = (ui_interface_line_t*)&(ui_g_Direction_Group_0.data[2]);
ui_interface_rect_t *ui_g_Direction_Group_NewRect = (ui_interface_rect_t*)&(ui_g_Direction_Group_0.data[3]);
ui_interface_line_t *ui_g_Direction_Group_Line_1 = (ui_interface_line_t*)&(ui_g_Direction_Group_0.data[4]);

void _ui_init_g_Direction_Group_0() {
    for (int i = 0; i < 5; i++) {
        ui_g_Direction_Group_0.data[i].figure_name[0] = 0;
        ui_g_Direction_Group_0.data[i].figure_name[1] = GROUP_ID;
        ui_g_Direction_Group_0.data[i].figure_name[2] = i + 0;
        ui_g_Direction_Group_0.data[i].operate_tpyel = 1;
    }
    for (int i = 5; i < 5; i++) {
        ui_g_Direction_Group_0.data[i].operate_tpyel = 0;
    }

    ui_g_Direction_Group_Line_2->figure_tpye = 0;
    ui_g_Direction_Group_Line_2->operate_tpyel = 1;
    ui_g_Direction_Group_Line_2->layer = 1;
    ui_g_Direction_Group_Line_2->color = 1;
    ui_g_Direction_Group_Line_2->start_x = 1185;
    ui_g_Direction_Group_Line_2->start_y = 384;
    ui_g_Direction_Group_Line_2->width = 4;
    ui_g_Direction_Group_Line_2->end_x = 1185;
    ui_g_Direction_Group_Line_2->end_y = 687;

    ui_g_Direction_Group_Line_3->figure_tpye = 0;
    ui_g_Direction_Group_Line_3->operate_tpyel = 1;
    ui_g_Direction_Group_Line_3->layer = 1;
    ui_g_Direction_Group_Line_3->color = 1;
    ui_g_Direction_Group_Line_3->start_x = 804;
    ui_g_Direction_Group_Line_3->start_y = 765;
    ui_g_Direction_Group_Line_3->width = 4;
    ui_g_Direction_Group_Line_3->end_x = 1107;
    ui_g_Direction_Group_Line_3->end_y = 765;

    ui_g_Direction_Group_Line_4->figure_tpye = 0;
    ui_g_Direction_Group_Line_4->operate_tpyel = 1;
    ui_g_Direction_Group_Line_4->layer = 1;
    ui_g_Direction_Group_Line_4->color = 1;
    ui_g_Direction_Group_Line_4->start_x = 804;
    ui_g_Direction_Group_Line_4->start_y = 305;
    ui_g_Direction_Group_Line_4->width = 4;
    ui_g_Direction_Group_Line_4->end_x = 1107;
    ui_g_Direction_Group_Line_4->end_y = 305;

    ui_g_Direction_Group_NewRect->figure_tpye = 1;
    ui_g_Direction_Group_NewRect->operate_tpyel = 1;
    ui_g_Direction_Group_NewRect->layer = 1;
    ui_g_Direction_Group_NewRect->color = 2;
    ui_g_Direction_Group_NewRect->start_x = 955;
    ui_g_Direction_Group_NewRect->start_y = 535;
    ui_g_Direction_Group_NewRect->width = 10;
    ui_g_Direction_Group_NewRect->end_x = 956;
    ui_g_Direction_Group_NewRect->end_y = 536;

    ui_g_Direction_Group_Line_1->figure_tpye = 0;
    ui_g_Direction_Group_Line_1->operate_tpyel = 1;
    ui_g_Direction_Group_Line_1->layer = 1;
    ui_g_Direction_Group_Line_1->color = 1;
    ui_g_Direction_Group_Line_1->start_x = 725;
    ui_g_Direction_Group_Line_1->start_y = 384;
    ui_g_Direction_Group_Line_1->width = 4;
    ui_g_Direction_Group_Line_1->end_x = 725;
    ui_g_Direction_Group_Line_1->end_y = 687;


    ui_proc_5_frame(&ui_g_Direction_Group_0);
    SEND_MESSAGE((uint8_t *) &ui_g_Direction_Group_0, sizeof(ui_g_Direction_Group_0));
}

void _ui_update_g_Direction_Group_0() {
    for (int i = 0; i < 5; i++) {
        ui_g_Direction_Group_0.data[i].operate_tpyel = 2;
    }

    ui_proc_5_frame(&ui_g_Direction_Group_0);
    SEND_MESSAGE((uint8_t *) &ui_g_Direction_Group_0, sizeof(ui_g_Direction_Group_0));
}

void _ui_remove_g_Direction_Group_0() {
    for (int i = 0; i < 5; i++) {
        ui_g_Direction_Group_0.data[i].operate_tpyel = 3;
    }

    ui_proc_5_frame(&ui_g_Direction_Group_0);
    SEND_MESSAGE((uint8_t *) &ui_g_Direction_Group_0, sizeof(ui_g_Direction_Group_0));
}


void ui_init_g_Direction_Group() {
    _ui_init_g_Direction_Group_0();
}

void ui_update_g_Direction_Group() {
    _ui_update_g_Direction_Group_0();
}

void ui_remove_g_Direction_Group() {
    _ui_remove_g_Direction_Group_0();
}

__attribute__((section (".RAM_D1"))) ui_2_frame_t ui_g_RunLine_Group_0;

ui_interface_line_t *ui_g_RunLine_Group_RunLine_1 = (ui_interface_line_t*)&(ui_g_RunLine_Group_0.data[0]);
ui_interface_line_t *ui_g_RunLine_Group_RunLine_2 = (ui_interface_line_t*)&(ui_g_RunLine_Group_0.data[1]);

void _ui_init_g_RunLine_Group_0() {
    for (int i = 0; i < 2; i++) {
        ui_g_RunLine_Group_0.data[i].figure_name[0] = 0;
        ui_g_RunLine_Group_0.data[i].figure_name[1] = GROUP_ID+1;
        ui_g_RunLine_Group_0.data[i].figure_name[2] = i + 0;
        ui_g_RunLine_Group_0.data[i].operate_tpyel = 1;
    }
    for (int i = 2; i < 2; i++) {
        ui_g_RunLine_Group_0.data[i].operate_tpyel = 0;
    }

    ui_g_RunLine_Group_RunLine_1->figure_tpye = 0;
    ui_g_RunLine_Group_RunLine_1->operate_tpyel = 1;
    ui_g_RunLine_Group_RunLine_1->layer = 0;
    ui_g_RunLine_Group_RunLine_1->color = 5;
    ui_g_RunLine_Group_RunLine_1->start_x = 577;
    ui_g_RunLine_Group_RunLine_1->start_y = 141;
    ui_g_RunLine_Group_RunLine_1->width = 4;
    ui_g_RunLine_Group_RunLine_1->end_x = 688;
    ui_g_RunLine_Group_RunLine_1->end_y = 510;

    ui_g_RunLine_Group_RunLine_2->figure_tpye = 0;
    ui_g_RunLine_Group_RunLine_2->operate_tpyel = 1;
    ui_g_RunLine_Group_RunLine_2->layer = 0;
    ui_g_RunLine_Group_RunLine_2->color = 5;
    ui_g_RunLine_Group_RunLine_2->start_x = 1354;
    ui_g_RunLine_Group_RunLine_2->start_y = 141;
    ui_g_RunLine_Group_RunLine_2->width = 4;
    ui_g_RunLine_Group_RunLine_2->end_x = 1222;
    ui_g_RunLine_Group_RunLine_2->end_y = 510;


    ui_proc_2_frame(&ui_g_RunLine_Group_0);
    SEND_MESSAGE((uint8_t *) &ui_g_RunLine_Group_0, sizeof(ui_g_RunLine_Group_0));
}

void _ui_update_g_RunLine_Group_0() {
    for (int i = 0; i < 2; i++) {
        ui_g_RunLine_Group_0.data[i].operate_tpyel = 2;
    }

    ui_proc_2_frame(&ui_g_RunLine_Group_0);
    SEND_MESSAGE((uint8_t *) &ui_g_RunLine_Group_0, sizeof(ui_g_RunLine_Group_0));
}

void _ui_remove_g_RunLine_Group_0() {
    for (int i = 0; i < 2; i++) {
        ui_g_RunLine_Group_0.data[i].operate_tpyel = 3;
    }

    ui_proc_2_frame(&ui_g_RunLine_Group_0);
    SEND_MESSAGE((uint8_t *) &ui_g_RunLine_Group_0, sizeof(ui_g_RunLine_Group_0));
}


void ui_init_g_RunLine_Group() {
    _ui_init_g_RunLine_Group_0();
}

void ui_update_g_RunLine_Group() {
    _ui_update_g_RunLine_Group_0();
}

void ui_remove_g_RunLine_Group() {
    _ui_remove_g_RunLine_Group_0();
}

