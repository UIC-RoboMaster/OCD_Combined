//
// Created by RM UI Designer
//

#include "ui_g_Super_Cap_Text_0.h"
#include "string.h"

#define FRAME_ID 0
#define GROUP_ID 2
#define START_ID 0

__attribute__((section (".AXI_SRAM"))) ui_string_frame_t ui_g_Super_Cap_Text_0;

ui_interface_string_t* ui_g_Super_Cap_Text_Super_Cap_Text = &ui_g_Super_Cap_Text_0.option;

void _ui_init_g_Super_Cap_Text_0() {
    ui_g_Super_Cap_Text_0.option.figure_name[0] = FRAME_ID;
    ui_g_Super_Cap_Text_0.option.figure_name[1] = GROUP_ID;
    ui_g_Super_Cap_Text_0.option.figure_name[2] = START_ID;
    ui_g_Super_Cap_Text_0.option.operate_tpyel = 1;
    ui_g_Super_Cap_Text_0.option.figure_tpye = 7;
    ui_g_Super_Cap_Text_0.option.layer = 2;
    ui_g_Super_Cap_Text_0.option.font_size = 30;
    ui_g_Super_Cap_Text_0.option.start_x = 7;
    ui_g_Super_Cap_Text_0.option.start_y = 687;
    ui_g_Super_Cap_Text_0.option.color = 3;
    ui_g_Super_Cap_Text_0.option.str_length = 9;
    ui_g_Super_Cap_Text_0.option.width = 3;
    strcpy(ui_g_Super_Cap_Text_Super_Cap_Text->string, "Super_Cap");

    ui_proc_string_frame(&ui_g_Super_Cap_Text_0);
    SEND_MESSAGE((uint8_t *) &ui_g_Super_Cap_Text_0, sizeof(ui_g_Super_Cap_Text_0));
}

void _ui_update_g_Super_Cap_Text_0() {
    ui_g_Super_Cap_Text_0.option.operate_tpyel = 2;

    ui_proc_string_frame(&ui_g_Super_Cap_Text_0);
    SEND_MESSAGE((uint8_t *) &ui_g_Super_Cap_Text_0, sizeof(ui_g_Super_Cap_Text_0));
}

void _ui_remove_g_Super_Cap_Text_0() {
    ui_g_Super_Cap_Text_0.option.operate_tpyel = 3;

    ui_proc_string_frame(&ui_g_Super_Cap_Text_0);
    SEND_MESSAGE((uint8_t *) &ui_g_Super_Cap_Text_0, sizeof(ui_g_Super_Cap_Text_0));
}