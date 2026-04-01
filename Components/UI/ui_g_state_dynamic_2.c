//
// Created by RM UI Designer
//

#include "ui_g_state_dynamic_2.h"
#include "string.h"

#define FRAME_ID 0
#define GROUP_ID 6
#define START_ID 2

ui_string_frame_t ui_g_state_dynamic_2;

ui_interface_string_t *ui_g_state_dynamic_text_autoaim_state = &ui_g_state_dynamic_2.option;

void _ui_init_g_state_dynamic_2()
{
    ui_g_state_dynamic_2.option.figure_name[0] = FRAME_ID;
    ui_g_state_dynamic_2.option.figure_name[1] = GROUP_ID;
    ui_g_state_dynamic_2.option.figure_name[2] = START_ID;
    ui_g_state_dynamic_2.option.operate_tpyel = 1;
    ui_g_state_dynamic_2.option.figure_tpye = 7;
    ui_g_state_dynamic_2.option.layer = 0;
    ui_g_state_dynamic_2.option.font_size = 20;
    ui_g_state_dynamic_2.option.start_x = 250;
    ui_g_state_dynamic_2.option.start_y = 730;
    ui_g_state_dynamic_2.option.color = 2;
    ui_g_state_dynamic_2.option.str_length = 9;
    ui_g_state_dynamic_2.option.width = 2;
    strcpy(ui_g_state_dynamic_text_autoaim_state->string, "OFFLINE");

    ui_proc_string_frame(&ui_g_state_dynamic_2);
    SEND_MESSAGE((uint8_t *)&ui_g_state_dynamic_2, sizeof(ui_g_state_dynamic_2));
}

void _ui_update_g_state_dynamic_2()
{
    ui_g_state_dynamic_2.option.operate_tpyel = 2;

    ui_proc_string_frame(&ui_g_state_dynamic_2);
    SEND_MESSAGE((uint8_t *)&ui_g_state_dynamic_2, sizeof(ui_g_state_dynamic_2));
}

void _ui_remove_g_state_dynamic_2()
{
    ui_g_state_dynamic_2.option.operate_tpyel = 3;

    ui_proc_string_frame(&ui_g_state_dynamic_2);
    SEND_MESSAGE((uint8_t *)&ui_g_state_dynamic_2, sizeof(ui_g_state_dynamic_2));
}
