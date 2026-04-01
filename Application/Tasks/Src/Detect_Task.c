/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : Detect_Task.c
  * @brief          : Detect task
  * @author         : GrassFan Wang
  * @date           : 2025/01/22
  * @version        : v1.1
  ******************************************************************************
  * @attention      : None
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "cmsis_os.h"
#include "Detect_Task.h"
#include "ui.h"
#include "remote_control.h"
#include "CAN_Task.h"
#include "Referee_System.h"
#include "Control_Task.h"
/* USER CODE BEGIN Header_Detect_Task */
/**
* @brief Function implementing the StartDetectTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_Detect_Task */

static void UI_Init();
 static void Supercap_UI_Update();


 TickType_t Detec_Task_SysTick = 0;

void Detect_Task(void const * argument)
{
  /* USER CODE BEGIN Detect_Task */
 
  /* Infinite loop */
  for(;;)
  {
    Detec_Task_SysTick = osKernelSysTick();
	     UI_Init();	
		Supercap_UI_Update();
       osDelay(1);
   }


  /* USER CODE END Detect_Task */
}

 static uint32_t Init_Systick = 0;
static void UI_Init(){



if(remote_ctrl.key.set.B==1){	
	if(Detec_Task_SysTick % 50 == 0 && Init_Systick == 0){
		 
			_ui_init_g_Supercap_Group_0();
	
	    Init_Systick = Detec_Task_SysTick;
		
		
		}else if(Detec_Task_SysTick  == Init_Systick + 50){
		
		  _ui_init_g_Shoot_Group_0();
			
			
		}else if(Detec_Task_SysTick  == Init_Systick + 100){
		  
		  _ui_init_g_Follow_Group_0();
		


		}else if(Detec_Task_SysTick  == Init_Systick + 150){
		  
	    _ui_init_g_Aim_Group_0();
			Init_Systick = 0;
		
	 }
 }else{
 
	 
 
      Init_Systick = 0;
 
 }
 
  
}

 static void Supercap_UI_Update(){
if(Detec_Task_SysTick % 30 == 0 ){
   ui_g_Supercap_Group_Supercap_Energy->end_x =580+SuperCap_Info.Cap_Percent*7.1f;
	ui_g_Supercap_Group_Sup_Number->number=SuperCap_Info.Cap_Percent;
	
if(Referee_System_Info.robot_status.mains_power_shooter_output==1)
{
ui_g_Supercap_Group_SHOOT->color = 2;
}
else
{
	ui_g_Supercap_Group_SHOOT->color = 7;
}
if(Control_Info.Chassis_Mode==1)
{
ui_g_Supercap_Group_Spin->color = 2;
}
else{
ui_g_Supercap_Group_Spin->color = 7;
}
	if(SuperCap_Info.Cap_Percent<60)
	{
    ui_g_Supercap_Group_Supercap_Energy->color = 1;
	}
	else if(SuperCap_Info.Cap_Percent<=30)
	{
	ui_g_Supercap_Group_Supercap_Energy->color = 4;
	}
	
	else
	{

    ui_g_Supercap_Group_Supercap_Energy->color = 2;
	
	}
	if(remote_ctrl.key.set.B!=1)
	{
_ui_update_g_Supercap_Group_0();
	}
	
	}

}


