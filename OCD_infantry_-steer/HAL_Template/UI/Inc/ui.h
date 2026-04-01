//
// Created by RM UI Designer
//

#ifndef UI_H
#define UI_H
#ifdef __cplusplus
extern "C" {
#endif

#include "ui_interface.h"
#include "Comm.h"

#include "ui_g.h"


#include "ui_g_chassis_dynamic_0.h"

extern void ui_init_g_RunLine_Group();
extern void ui_update_g_RunLine_Group();
extern void ui_remove_g_RunLine_Group();
extern void ui_init_g_Direction_Group();
extern void ui_update_g_Direction_Group();
extern void ui_remove_g_Direction_Group();

#define ui_init_g_chassis_dynamic() \
    _ui_init_g_chassis_dynamic_0()

#define ui_update_g_chassis_dynamic() \
    _ui_update_g_chassis_dynamic_0()

#define ui_remove_g_chassis_dynamic() \
    _ui_remove_g_chassis_dynamic_0()

#include "ui_g_Supercap_Group_0.h"

#define ui_init_g_Supercap_Group() \
_ui_init_g_Supercap_Group_0()

#define ui_update_g_Supercap_Group() \
_ui_update_g_Supercap_Group_0()

#define ui_remove_g_Supercap_Group() \
_ui_remove_g_Supercap_Group_0()
    

#include "ui_g_Supercap_percent_Group_0.h"

#define ui_init_g_Supercap_percent_Group() \
_ui_init_g_Supercap_percent_Group_0()

#define ui_update_g_Supercap_percent_Group() \
_ui_update_g_Supercap_percent_Group_0()

#define ui_remove_g_Supercap_percent_Group() \
_ui_remove_g_Supercap_percent_Group_0()

#include "ui_g_Gimbal_Group_0.h"

#define ui_init_g_Gimbal_Group() \
_ui_init_g_Gimbal_Group_0()

#define ui_update_g_Gimbal_Group() \
_ui_update_g_Gimbal_Group_0()

#define ui_remove_g_Gimbal_Group() \
_ui_remove_g_Gimbal_Group_0()
    

#include "ui_g_Shoot_Group_0.h"

#define ui_init_g_Shoot_Group() \
_ui_init_g_Shoot_Group_0()

#define ui_update_g_Shoot_Group() \
_ui_update_g_Shoot_Group_0()

#define ui_remove_g_Shoot_Group() \
_ui_remove_g_Shoot_Group_0()
    

#include "ui_g_Chassis_0.h"

#define ui_init_g_Chassis() \
_ui_init_g_Chassis_0()

#define ui_update_g_Chassis() \
_ui_update_g_Chassis_0()

#define ui_remove_g_Chassis() \
_ui_remove_g_Chassis_0()
    

#include "ui_g_Mode_Group_0.h"

#define ui_init_g_Mode_Group() \
_ui_init_g_Mode_Group_0()

#define ui_update_g_Mode_Group() \
_ui_update_g_Mode_Group_0()

#define ui_remove_g_Mode_Group() \
_ui_remove_g_Mode_Group_0()
    

#include "ui_g_Aim_Group_0.h"

#define ui_init_g_Aim_Group() \
_ui_init_g_Aim_Group_0()

#define ui_update_g_Aim_Group() \
_ui_update_g_Aim_Group_0()

#define ui_remove_g_Aim_Group() \
_ui_remove_g_Aim_Group_0()
    

#ifdef __cplusplus
}
#endif

#endif //UI_H
