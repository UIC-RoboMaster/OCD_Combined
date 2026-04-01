//
// Created by RM UI Designer
//

#include "ui_g_warning_dynamic_1.h"
#include "string.h"

#define FRAME_ID 0
#define GROUP_ID 7
#define START_ID 1

ui_string_frame_t ui_g_warning_dynamic_1;

ui_interface_string_t *ui_g_warning_dynamic_text_init_shooter = &ui_g_warning_dynamic_1.option;

void _ui_init_g_warning_dynamic_1()
{
    ui_g_warning_dynamic_1.option.figure_name[0] = FRAME_ID;
    ui_g_warning_dynamic_1.option.figure_name[1] = GROUP_ID;
    ui_g_warning_dynamic_1.option.figure_name[2] = START_ID;
    ui_g_warning_dynamic_1.option.operate_tpyel = 1;
    ui_g_warning_dynamic_1.option.figure_tpye = 7;
    ui_g_warning_dynamic_1.option.layer = 0;
    ui_g_warning_dynamic_1.option.font_size = 34;
    ui_g_warning_dynamic_1.option.start_x = 640;
    ui_g_warning_dynamic_1.option.start_y = 740;
    ui_g_warning_dynamic_1.option.color = 4;
    ui_g_warning_dynamic_1.option.str_length = 19;
    ui_g_warning_dynamic_1.option.width = 3;
    strcpy(ui_g_warning_dynamic_text_init_shooter->string, "PLEASE INIT SHOOTER");

    ui_proc_string_frame(&ui_g_warning_dynamic_1);
    SEND_MESSAGE((uint8_t *)&ui_g_warning_dynamic_1, sizeof(ui_g_warning_dynamic_1));
}

void _ui_update_g_warning_dynamic_1()
{
    ui_g_warning_dynamic_1.option.operate_tpyel = 2;

    ui_proc_string_frame(&ui_g_warning_dynamic_1);
    SEND_MESSAGE((uint8_t *)&ui_g_warning_dynamic_1, sizeof(ui_g_warning_dynamic_1));
}

void _ui_remove_g_warning_dynamic_1()
{
    ui_g_warning_dynamic_1.option.operate_tpyel = 3;

    ui_proc_string_frame(&ui_g_warning_dynamic_1);
    SEND_MESSAGE((uint8_t *)&ui_g_warning_dynamic_1, sizeof(ui_g_warning_dynamic_1));
}
