//
// Created by RM UI Designer
//

#include "ui_g_state_dynamic_4.h"
#include "string.h"

#define FRAME_ID 0
#define GROUP_ID 6
#define START_ID 4

ui_string_frame_t ui_g_state_dynamic_4;

ui_interface_string_t *ui_g_state_dynamic_text_mini_p_state = &ui_g_state_dynamic_4.option;

void _ui_init_g_state_dynamic_4()
{
    ui_g_state_dynamic_4.option.figure_name[0] = FRAME_ID;
    ui_g_state_dynamic_4.option.figure_name[1] = GROUP_ID;
    ui_g_state_dynamic_4.option.figure_name[2] = START_ID;
    ui_g_state_dynamic_4.option.operate_tpyel = 1;
    ui_g_state_dynamic_4.option.figure_tpye = 7;
    ui_g_state_dynamic_4.option.layer = 0;
    ui_g_state_dynamic_4.option.font_size = 20;
    ui_g_state_dynamic_4.option.start_x = 250;
    ui_g_state_dynamic_4.option.start_y = 630;
    ui_g_state_dynamic_4.option.color = 1;
    ui_g_state_dynamic_4.option.str_length = 3;
    ui_g_state_dynamic_4.option.width = 2;
    strcpy(ui_g_state_dynamic_text_mini_p_state->string, "LOW");

    ui_proc_string_frame(&ui_g_state_dynamic_4);
    SEND_MESSAGE((uint8_t *)&ui_g_state_dynamic_4, sizeof(ui_g_state_dynamic_4));
}

void _ui_update_g_state_dynamic_4()
{
    ui_g_state_dynamic_4.option.operate_tpyel = 2;

    ui_proc_string_frame(&ui_g_state_dynamic_4);
    SEND_MESSAGE((uint8_t *)&ui_g_state_dynamic_4, sizeof(ui_g_state_dynamic_4));
}

void _ui_remove_g_state_dynamic_4()
{
    ui_g_state_dynamic_4.option.operate_tpyel = 3;

    ui_proc_string_frame(&ui_g_state_dynamic_4);
    SEND_MESSAGE((uint8_t *)&ui_g_state_dynamic_4, sizeof(ui_g_state_dynamic_4));
}
