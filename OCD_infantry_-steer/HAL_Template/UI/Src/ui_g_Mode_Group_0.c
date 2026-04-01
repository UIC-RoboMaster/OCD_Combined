//
// Created by RM UI Designer
//

#include "ui_g_Mode_Group_0.h"

#define FRAME_ID 0
#define GROUP_ID 5
#define START_ID 0
#define OBJ_NUM 5
#define FRAME_OBJ_NUM 5

__attribute__((section (".RAM_D1")))  CAT(ui_, CAT(FRAME_OBJ_NUM, _frame_t)) ui_g_Mode_Group_0;
ui_interface_round_t *ui_g_Mode_Group_Shoot_Mode = (ui_interface_round_t *)&(ui_g_Mode_Group_0.data[0]);
ui_interface_round_t *ui_g_Mode_Group_Gimbal_mode = (ui_interface_round_t *)&(ui_g_Mode_Group_0.data[1]);
ui_interface_round_t *ui_g_Mode_Group_Chassis_Mode = (ui_interface_round_t *)&(ui_g_Mode_Group_0.data[2]);
ui_interface_rect_t *ui_g_Mode_Group_Vision_Rect = (ui_interface_rect_t *)&(ui_g_Mode_Group_0.data[3]);
ui_interface_line_t *ui_g_Mode_Group_Mode_Reserved2 = (ui_interface_line_t *)&(ui_g_Mode_Group_0.data[4]);

void _ui_init_g_Mode_Group_0() {
    for (int i = 0; i < OBJ_NUM; i++) {
        ui_g_Mode_Group_0.data[i].figure_name[0] = FRAME_ID;
        ui_g_Mode_Group_0.data[i].figure_name[1] = GROUP_ID;
        ui_g_Mode_Group_0.data[i].figure_name[2] = i + START_ID;
        ui_g_Mode_Group_0.data[i].operate_tpyel = 1;
    }
    for (int i = OBJ_NUM; i < FRAME_OBJ_NUM; i++) {
        ui_g_Mode_Group_0.data[i].operate_tpyel = 0;
    }

    ui_g_Mode_Group_Shoot_Mode->figure_tpye = 2;
    ui_g_Mode_Group_Shoot_Mode->layer = 0;
    ui_g_Mode_Group_Shoot_Mode->r = 5;
    ui_g_Mode_Group_Shoot_Mode->start_x = 230;
    ui_g_Mode_Group_Shoot_Mode->start_y = 690;
    ui_g_Mode_Group_Shoot_Mode->color = 2;
    ui_g_Mode_Group_Shoot_Mode->width = 30;

    ui_g_Mode_Group_Gimbal_mode->figure_tpye = 2;
    ui_g_Mode_Group_Gimbal_mode->layer = 0;
    ui_g_Mode_Group_Gimbal_mode->r = 5;
    ui_g_Mode_Group_Gimbal_mode->start_x = 230;
    ui_g_Mode_Group_Gimbal_mode->start_y = 637;
    ui_g_Mode_Group_Gimbal_mode->color = 2;
    ui_g_Mode_Group_Gimbal_mode->width = 30;

    ui_g_Mode_Group_Chassis_Mode->figure_tpye = 2;
    ui_g_Mode_Group_Chassis_Mode->layer = 0;
    ui_g_Mode_Group_Chassis_Mode->r = 5;
    ui_g_Mode_Group_Chassis_Mode->start_x = 230;
    ui_g_Mode_Group_Chassis_Mode->start_y = 582;
    ui_g_Mode_Group_Chassis_Mode->color = 2;
    ui_g_Mode_Group_Chassis_Mode->width = 30;

		ui_g_Mode_Group_Vision_Rect->figure_tpye = 1;
    ui_g_Mode_Group_Vision_Rect->layer = 0;
    ui_g_Mode_Group_Vision_Rect->start_x = 710 ;
    ui_g_Mode_Group_Vision_Rect->start_y = 313;
		ui_g_Mode_Group_Vision_Rect->color = 7;
    ui_g_Mode_Group_Vision_Rect->width = 3;
    ui_g_Mode_Group_Vision_Rect->end_x = 1200;
    ui_g_Mode_Group_Vision_Rect->end_y = 753;

    ui_g_Mode_Group_Mode_Reserved2->figure_tpye = 0;
    ui_g_Mode_Group_Mode_Reserved2->layer = 0;
    ui_g_Mode_Group_Mode_Reserved2->start_x = 14;
    ui_g_Mode_Group_Mode_Reserved2->start_y = 558;
    ui_g_Mode_Group_Mode_Reserved2->end_x = 19;
    ui_g_Mode_Group_Mode_Reserved2->end_y = 563;
    ui_g_Mode_Group_Mode_Reserved2->color = 0;
    ui_g_Mode_Group_Mode_Reserved2->width = 1;


    CAT(ui_proc_, CAT(FRAME_OBJ_NUM, _frame))(&ui_g_Mode_Group_0);
    SEND_MESSAGE((uint8_t *) &ui_g_Mode_Group_0, sizeof(ui_g_Mode_Group_0));
}

void _ui_update_g_Mode_Group_0() {
    for (int i = 0; i < OBJ_NUM; i++) {
        ui_g_Mode_Group_0.data[i].operate_tpyel = 2;
    }

    CAT(ui_proc_, CAT(FRAME_OBJ_NUM, _frame))(&ui_g_Mode_Group_0);
    SEND_MESSAGE((uint8_t *) &ui_g_Mode_Group_0, sizeof(ui_g_Mode_Group_0));
}

void _ui_remove_g_Mode_Group_0() {
    for (int i = 0; i < OBJ_NUM; i++) {
        ui_g_Mode_Group_0.data[i].operate_tpyel = 3;
    }

    CAT(ui_proc_, CAT(FRAME_OBJ_NUM, _frame))(&ui_g_Mode_Group_0);
    SEND_MESSAGE((uint8_t *) &ui_g_Mode_Group_0, sizeof(ui_g_Mode_Group_0));
}
