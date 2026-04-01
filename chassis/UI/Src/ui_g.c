//
// Created by RM UI Designer
// Static Edition
//

#include <string.h>

#include "ui_interface.h"

ui_5_frame_t ui_g_Aim_Group_0;

ui_interface_line_t *ui_g_Aim_Group_upright = (ui_interface_line_t*)&(ui_g_Aim_Group_0.data[0]);
ui_interface_line_t *ui_g_Aim_Group_horizontal1 = (ui_interface_line_t*)&(ui_g_Aim_Group_0.data[1]);
ui_interface_line_t *ui_g_Aim_Group_horizontal2 = (ui_interface_line_t*)&(ui_g_Aim_Group_0.data[2]);
ui_interface_line_t *ui_g_Aim_Group_horizontal3 = (ui_interface_line_t*)&(ui_g_Aim_Group_0.data[3]);
ui_interface_line_t *ui_g_Aim_Group_horizontal4 = (ui_interface_line_t*)&(ui_g_Aim_Group_0.data[4]);

void _ui_init_g_Aim_Group_0() {
    for (int i = 0; i < 5; i++) {
        ui_g_Aim_Group_0.data[i].figure_name[0] = 0;
        ui_g_Aim_Group_0.data[i].figure_name[1] = 0;
        ui_g_Aim_Group_0.data[i].figure_name[2] = i + 0;
        ui_g_Aim_Group_0.data[i].operate_type = 1;
    }
    for (int i = 5; i < 5; i++) {
        ui_g_Aim_Group_0.data[i].operate_type = 0;
    }

    ui_g_Aim_Group_upright->figure_type = 0;
    ui_g_Aim_Group_upright->operate_type = 1;
    ui_g_Aim_Group_upright->layer = 0;
    ui_g_Aim_Group_upright->color = 0;
    ui_g_Aim_Group_upright->start_x = 960;
    ui_g_Aim_Group_upright->start_y = 270;
    ui_g_Aim_Group_upright->width = 1;
    ui_g_Aim_Group_upright->end_x = 960;
    ui_g_Aim_Group_upright->end_y = 806;

    ui_g_Aim_Group_horizontal1->figure_type = 0;
    ui_g_Aim_Group_horizontal1->operate_type = 1;
    ui_g_Aim_Group_horizontal1->layer = 1;
    ui_g_Aim_Group_horizontal1->color = 0;
    ui_g_Aim_Group_horizontal1->start_x = 568;
    ui_g_Aim_Group_horizontal1->start_y = 540;
    ui_g_Aim_Group_horizontal1->width = 1;
    ui_g_Aim_Group_horizontal1->end_x = 1353;
    ui_g_Aim_Group_horizontal1->end_y = 540;

    ui_g_Aim_Group_horizontal2->figure_type = 0;
    ui_g_Aim_Group_horizontal2->operate_type = 1;
    ui_g_Aim_Group_horizontal2->layer = 2;
    ui_g_Aim_Group_horizontal2->color = 0;
    ui_g_Aim_Group_horizontal2->start_x = 754;
    ui_g_Aim_Group_horizontal2->start_y = 456;
    ui_g_Aim_Group_horizontal2->width = 1;
    ui_g_Aim_Group_horizontal2->end_x = 1177;
    ui_g_Aim_Group_horizontal2->end_y = 456;

    ui_g_Aim_Group_horizontal3->figure_type = 0;
    ui_g_Aim_Group_horizontal3->operate_type = 1;
    ui_g_Aim_Group_horizontal3->layer = 3;
    ui_g_Aim_Group_horizontal3->color = 0;
    ui_g_Aim_Group_horizontal3->start_x = 756;
    ui_g_Aim_Group_horizontal3->start_y = 374;
    ui_g_Aim_Group_horizontal3->width = 1;
    ui_g_Aim_Group_horizontal3->end_x = 1185;
    ui_g_Aim_Group_horizontal3->end_y = 374;

    ui_g_Aim_Group_horizontal4->figure_type = 0;
    ui_g_Aim_Group_horizontal4->operate_type = 1;
    ui_g_Aim_Group_horizontal4->layer = 4;
    ui_g_Aim_Group_horizontal4->color = 0;
    ui_g_Aim_Group_horizontal4->start_x = 758;
    ui_g_Aim_Group_horizontal4->start_y = 291;
    ui_g_Aim_Group_horizontal4->width = 1;
    ui_g_Aim_Group_horizontal4->end_x = 1181;
    ui_g_Aim_Group_horizontal4->end_y = 291;


    ui_proc_5_frame(&ui_g_Aim_Group_0);
    SEND_MESSAGE((uint8_t *) &ui_g_Aim_Group_0, sizeof(ui_g_Aim_Group_0));
}

void _ui_update_g_Aim_Group_0() {
    for (int i = 0; i < 5; i++) {
        ui_g_Aim_Group_0.data[i].operate_type = 2;
    }

    ui_proc_5_frame(&ui_g_Aim_Group_0);
    SEND_MESSAGE((uint8_t *) &ui_g_Aim_Group_0, sizeof(ui_g_Aim_Group_0));
}

void _ui_remove_g_Aim_Group_0() {
    for (int i = 0; i < 5; i++) {
        ui_g_Aim_Group_0.data[i].operate_type = 3;
    }

    ui_proc_5_frame(&ui_g_Aim_Group_0);
    SEND_MESSAGE((uint8_t *) &ui_g_Aim_Group_0, sizeof(ui_g_Aim_Group_0));
}


void ui_init_g_Aim_Group() {
    _ui_init_g_Aim_Group_0();
}

void ui_update_g_Aim_Group() {
    _ui_update_g_Aim_Group_0();
}

void ui_remove_g_Aim_Group() {
    _ui_remove_g_Aim_Group_0();
}

ui_5_frame_t ui_g_Chassis_Group_0;

ui_interface_arc_t *ui_g_Chassis_Group_NewArc7 = (ui_interface_arc_t*)&(ui_g_Chassis_Group_0.data[0]);
ui_interface_rect_t *ui_g_Chassis_Group_NewRect8 = (ui_interface_rect_t*)&(ui_g_Chassis_Group_0.data[1]);
ui_interface_line_t *ui_g_Chassis_Group_NewLine9 = (ui_interface_line_t*)&(ui_g_Chassis_Group_0.data[2]);

void _ui_init_g_Chassis_Group_0() {
    for (int i = 0; i < 3; i++) {
        ui_g_Chassis_Group_0.data[i].figure_name[0] = 0;
        ui_g_Chassis_Group_0.data[i].figure_name[1] = 1;
        ui_g_Chassis_Group_0.data[i].figure_name[2] = i + 0;
        ui_g_Chassis_Group_0.data[i].operate_type = 1;
    }
    for (int i = 3; i < 5; i++) {
        ui_g_Chassis_Group_0.data[i].operate_type = 0;
    }

    ui_g_Chassis_Group_NewArc7->figure_type = 4;
    ui_g_Chassis_Group_NewArc7->operate_type = 1;
    ui_g_Chassis_Group_NewArc7->layer = 6;
    ui_g_Chassis_Group_NewArc7->color = 1;
    ui_g_Chassis_Group_NewArc7->start_x = 954;
    ui_g_Chassis_Group_NewArc7->start_y = 529;
    ui_g_Chassis_Group_NewArc7->width = 10;
    ui_g_Chassis_Group_NewArc7->start_angle = 318;
    ui_g_Chassis_Group_NewArc7->end_angle = 45;
    ui_g_Chassis_Group_NewArc7->rx = 74;
    ui_g_Chassis_Group_NewArc7->ry = 73;

    ui_g_Chassis_Group_NewRect8->figure_type = 1;
    ui_g_Chassis_Group_NewRect8->operate_type = 1;
    ui_g_Chassis_Group_NewRect8->layer = 7;
    ui_g_Chassis_Group_NewRect8->color = 0;
    ui_g_Chassis_Group_NewRect8->start_x = 666;
    ui_g_Chassis_Group_NewRect8->start_y = 110;
    ui_g_Chassis_Group_NewRect8->width = 1;
    ui_g_Chassis_Group_NewRect8->end_x = 1275;
    ui_g_Chassis_Group_NewRect8->end_y = 160;

    ui_g_Chassis_Group_NewLine9->figure_type = 0;
    ui_g_Chassis_Group_NewLine9->operate_type = 1;
    ui_g_Chassis_Group_NewLine9->layer = 8;
    ui_g_Chassis_Group_NewLine9->color = 3;
    ui_g_Chassis_Group_NewLine9->start_x = 666;
    ui_g_Chassis_Group_NewLine9->start_y = 112;
    ui_g_Chassis_Group_NewLine9->width = 47;
    ui_g_Chassis_Group_NewLine9->end_x = 1275;
    ui_g_Chassis_Group_NewLine9->end_y = 112;


    ui_proc_5_frame(&ui_g_Chassis_Group_0);
    SEND_MESSAGE((uint8_t *) &ui_g_Chassis_Group_0, sizeof(ui_g_Chassis_Group_0));
}

void _ui_update_g_Chassis_Group_0() {
    for (int i = 0; i < 3; i++) {
        ui_g_Chassis_Group_0.data[i].operate_type = 2;
    }

    ui_proc_5_frame(&ui_g_Chassis_Group_0);
    SEND_MESSAGE((uint8_t *) &ui_g_Chassis_Group_0, sizeof(ui_g_Chassis_Group_0));
}

void _ui_remove_g_Chassis_Group_0() {
    for (int i = 0; i < 3; i++) {
        ui_g_Chassis_Group_0.data[i].operate_type = 3;
    }

    ui_proc_5_frame(&ui_g_Chassis_Group_0);
    SEND_MESSAGE((uint8_t *) &ui_g_Chassis_Group_0, sizeof(ui_g_Chassis_Group_0));
}


void ui_init_g_Chassis_Group() {
    _ui_init_g_Chassis_Group_0();
}

void ui_update_g_Chassis_Group() {
    _ui_update_g_Chassis_Group_0();
}

void ui_remove_g_Chassis_Group() {
    _ui_remove_g_Chassis_Group_0();
}

ui_1_frame_t ui_g_Fluoroscopy_Group_0;

ui_interface_rect_t *ui_g_Fluoroscopy_Group_NewRect5 = (ui_interface_rect_t*)&(ui_g_Fluoroscopy_Group_0.data[0]);

void _ui_init_g_Fluoroscopy_Group_0() {
    for (int i = 0; i < 1; i++) {
        ui_g_Fluoroscopy_Group_0.data[i].figure_name[0] = 0;
        ui_g_Fluoroscopy_Group_0.data[i].figure_name[1] = 2;
        ui_g_Fluoroscopy_Group_0.data[i].figure_name[2] = i + 0;
        ui_g_Fluoroscopy_Group_0.data[i].operate_type = 1;
    }
    for (int i = 1; i < 1; i++) {
        ui_g_Fluoroscopy_Group_0.data[i].operate_type = 0;
    }

    ui_g_Fluoroscopy_Group_NewRect5->figure_type = 1;
    ui_g_Fluoroscopy_Group_NewRect5->operate_type = 1;
    ui_g_Fluoroscopy_Group_NewRect5->layer = 5;
    ui_g_Fluoroscopy_Group_NewRect5->color = 0;
    ui_g_Fluoroscopy_Group_NewRect5->start_x = 1276;
    ui_g_Fluoroscopy_Group_NewRect5->start_y = 542;
    ui_g_Fluoroscopy_Group_NewRect5->width = 1;
    ui_g_Fluoroscopy_Group_NewRect5->end_x = 1367;
    ui_g_Fluoroscopy_Group_NewRect5->end_y = 630;


    ui_proc_1_frame(&ui_g_Fluoroscopy_Group_0);
    SEND_MESSAGE((uint8_t *) &ui_g_Fluoroscopy_Group_0, sizeof(ui_g_Fluoroscopy_Group_0));
}

void _ui_update_g_Fluoroscopy_Group_0() {
    for (int i = 0; i < 1; i++) {
        ui_g_Fluoroscopy_Group_0.data[i].operate_type = 2;
    }

    ui_proc_1_frame(&ui_g_Fluoroscopy_Group_0);
    SEND_MESSAGE((uint8_t *) &ui_g_Fluoroscopy_Group_0, sizeof(ui_g_Fluoroscopy_Group_0));
}

void _ui_remove_g_Fluoroscopy_Group_0() {
    for (int i = 0; i < 1; i++) {
        ui_g_Fluoroscopy_Group_0.data[i].operate_type = 3;
    }

    ui_proc_1_frame(&ui_g_Fluoroscopy_Group_0);
    SEND_MESSAGE((uint8_t *) &ui_g_Fluoroscopy_Group_0, sizeof(ui_g_Fluoroscopy_Group_0));
}


void ui_init_g_Fluoroscopy_Group() {
    _ui_init_g_Fluoroscopy_Group_0();
}

void ui_update_g_Fluoroscopy_Group() {
    _ui_update_g_Fluoroscopy_Group_0();
}

void ui_remove_g_Fluoroscopy_Group() {
    _ui_remove_g_Fluoroscopy_Group_0();
}

