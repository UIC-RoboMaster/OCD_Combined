/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : Detect_Task.h
  * @brief          : Detect task
  * @author         : GrassFan Wang
  * @date           : 2025/01/22
  * @version        : v1.0
  ******************************************************************************
  * @attention      : None
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "cmsis_os.h"
#include "Detect_Task.h"
#include "Control_Task.h"
#include "Remote_Control.h"
#include "bsp_gpio.h"
#include "ui.h"
#include "Image_Transmission.h"
#include "ui_g_CAP_0.h"
#include "Referee_System.h"

/**
  * @note turn on:  800
	*       turn off: 4150
	*/

/* USER CODE BEGIN Header_Detect_Task */
/**
* @brief Function implementing the StartDetectTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_Detect_Task */

TickType_t Init_Systick ;
TickType_t Update_Systick ;
TickType_t  Detect_Task_Tick;
uint32_t  Init_Tick;
uint32_t  Update_Systick;
uint32_t Last_Systick;
uint32_t Last_Systick1;
float L1_LINE = 56;
float L2_LINE = 106;
static void UI_Init();
static void UI_Updat();
//static void KeyBoard_Updat();
static void Mode_Calucate(void);
void Detect_Task(void const * argument)
{
  /* USER CODE BEGIN Detect_Task */
//  TickType_t systick = 0;
	
//TickType_t Init_Systick = 0;
//TickType_t Update_Systick = 0;

  /* Infinite loop */
  for(;;)
  {
//Detect_Task_Tick = osKernelSysTick();
		Init_Systick=osKernelSysTick();
		Update_Systick=osKernelSysTick();
		  UI_Init();
	  	UI_Updat();
		// KeyBoard_Updat();
      osDelay(1);
  }
  /* USER CODE END Detect_Task */
}

		static void UI_Init()
{

    if (remote_ctrl.key.set.B == 1){
			
				Last_Systick1 = 0;
			
      if (Init_Systick % 50 == 0 && Last_Systick == 0){
				
	     	ui_init_g_View();
		   	    
        Last_Systick = Init_Systick;

			}else if(Init_Systick == Last_Systick + 50 ){
			
					 ui_init_g_CAP();
      	 
			
			}else if(Init_Systick == Last_Systick + 100 ){
			
		        ui_init_g_Leg_R();
				     
				
			}else if(Init_Systick == Last_Systick + 150 ){
			
      ui_init_g_Leg_L();

			
			}
				else if(Init_Systick == Last_Systick + 200 ){
			
		   	_ui_init_g_Super_Cap_Text_0();
			
			}else if(Init_Systick == Last_Systick + 250 ){
			
         _ui_init_g_SHOOT_TEXT_0();
		
			}else if(Init_Systick == Last_Systick + 300 ){
			
			 ui_init_g_Energy_Text();
			
			}else if(Init_Systick == Last_Systick + 400 ){
			
			ui_init_g_Energy_Float() ;
			
			}else if(Init_Systick == Last_Systick + 450 ){
			
			ui_init_g_chassis_dynamic();
			
			}else if(Init_Systick == Last_Systick + 500 ){
			
			 ui_init_g_Shoot();
			
			}else if(Init_Systick == Last_Systick + 550 ){
			
			 ui_init_g_CHASSMIS_TEXT();
			
			}else if(Init_Systick == Last_Systick + 600 ){
			
			 Last_Systick = 0;
			
			}



		
		}
}
		
void UI_Updat(){

 if(remote_ctrl.key.set.B != 1){
			
			  Last_Systick = 0;
	  if(Update_Systick % 30 == 0 && Last_Systick1==0){
		 
		 if(Control_Info.Control_Spin == CHASSMIS_SPIN){
		 
		 ui_g_CAP_Spin_Flag->color = 2;
		 
		 }else if(Control_Info.Control_Spin == CHASSMIS_SPIN_OFF){
		 
		 ui_g_CAP_Spin_Flag->color = 3;
			 
		 }
		 
		 if(Referee_System_Info.robot_status.mains_power_shooter_output == 1){
		 
		 ui_g_CAP_SHOOT_Flag->color = 2;
		 
		 }else if(Referee_System_Info.robot_status.mains_power_shooter_output == 0) {
			 
			 ui_g_CAP_SHOOT_Flag->color = 3;
		 
		 }
		 
		 if(Control_Info.SuperPower_Flag == 1){
		 
		 ui_g_CAP_Super_Cap_Flag->color = 2;
		 
		 }else if(Control_Info.SuperPower_Flag == 0){
		 
		  ui_g_CAP_Super_Cap_Flag->color = 3;
		 
		 }
		 
		  ui_g_CAP_CAP_Number->number = (int32_t)(Power_Info.Percent_Cap);
		 
			ui_update_g_CAP();
	    Last_Systick1 = Update_Systick;
		
		}else if(Update_Systick  == Last_Systick1 + 30){
		
		
			ui_g_View_CAP_Rect_ALL->end_x = ui_g_View_CAP_Rect_ALL->start_x + (1199 - 666)* ( Power_Info.Percent_Cap ) * 0.01f;

			if (Power_Info.Percent_Cap >= 60)
					 
        ui_g_View_CAP_Rect_ALL->color = 1;
				 
      else if (Power_Info.Percent_Cap < 60 &&Power_Info.Percent_Cap >= 30)
				
        ui_g_View_CAP_Rect_ALL->color = 2;
			
      else if (Power_Info.Percent_Cap < 30)
				
       ui_g_View_CAP_Rect_ALL->color = 6;
			
			if( Control_Info.Jump_Constant_Velocity_Flag == 0){
				
			  ui_g_View_View_Line_L->color = 6;
			  ui_g_View_View_Line_R->color = 6;
			
			}else if(Control_Info.Jump_Constant_Velocity_Flag == 1){
			
			  ui_g_View_View_Line_L->color = 2;
			  ui_g_View_View_Line_R->color = 2;			
			}
			
//			if(Control_Info.Tigger.Vision_IF_Fire== 1){
//			
//				ui_g_View_View_Rect->color = 2;
//			
//			}else {
//			
//			 ui_g_View_View_Rect->color = 5;
//			
//			}
			
	   	ui_update_g_View();
		
		}	else if(Update_Systick  == Last_Systick1 + 60){
		
	ui_g_Leg_L_L4->start_x =  ui_g_Leg_L_L5->end_x - L1_LINE * (arm_cos_f32(Control_Info.R_Leg_Info.VMC.Phi1-0.15));
  ui_g_Leg_L_L4->start_y =  ui_g_Leg_L_L5->end_y - L1_LINE * (arm_sin_f32(Control_Info.R_Leg_Info.VMC.Phi1-0.15));
 
 ui_g_Leg_L_L1->start_x =  ui_g_Leg_L_L5->start_x - L1_LINE * (arm_cos_f32(Control_Info.R_Leg_Info.VMC.Phi4+0.15));
 ui_g_Leg_L_L1->start_y =  ui_g_Leg_L_L5->start_y - L1_LINE * (arm_sin_f32(Control_Info.R_Leg_Info.VMC.Phi4+0.15));

 ui_g_Leg_L_L2->start_x = 	 ui_g_Leg_L_L5->end_x  -( 106 * arm_cos_f32(Control_Info.R_Leg_Info.VMC.Phi2) + L1_LINE * arm_cos_f32(Control_Info.R_Leg_Info.VMC.Phi1-0.15)) ; 
 ui_g_Leg_L_L2->start_y =   ui_g_Leg_L_L5->end_y  -( L1_LINE * arm_sin_f32(Control_Info.R_Leg_Info.VMC.Phi1-0.15) + 106 * arm_sin_f32(Control_Info.R_Leg_Info.VMC.Phi2)); 

 ui_g_Leg_L_L2->end_x = 	  ui_g_Leg_L_L4->start_x;
 ui_g_Leg_L_L2->end_y =    ui_g_Leg_L_L4->start_y;
	
	
 ui_g_Leg_L_L3->end_x =   ui_g_Leg_L_L1->start_x;
 ui_g_Leg_L_L3->end_y =   ui_g_Leg_L_L1->start_y;

 ui_g_Leg_L_L3->start_x =   ui_g_Leg_L_L2->start_x;
 ui_g_Leg_L_L3->start_y =   ui_g_Leg_L_L2->start_y;
			
			

			
			if(Control_Info.Leg_Length_Mode == CHASSMIS_LEG_HIGH){

			ui_g_Leg_L_L5->color = 5;
			ui_g_Leg_L_L1->color = 5;
			ui_g_Leg_L_L2->color = 5;
			ui_g_Leg_L_L3->color = 5;
			ui_g_Leg_L_L4->color = 5;			
			
			}else if(Control_Info.Leg_Length_Mode == CHASSMIS_LEG_LOW){
			
			ui_g_Leg_L_L5->color = 3;
			ui_g_Leg_L_L1->color = 3;
			ui_g_Leg_L_L2->color = 3;
			ui_g_Leg_L_L3->color = 3;
			ui_g_Leg_L_L4->color = 3;				
			
			}
			
		if(Control_Info.Control_Stool == CHASSMIS_STOOL){
			
			ui_g_Leg_L_L5->color = 6;
			ui_g_Leg_L_L1->color = 6;
			ui_g_Leg_L_L2->color = 6;
			ui_g_Leg_L_L3->color = 6;
			ui_g_Leg_L_L4->color = 6;
			
			}
		
			if(Control_Info.Control_State == CHASSMIS_WEAK){
				
			ui_g_Leg_L_L5->color = 4;
			ui_g_Leg_L_L1->color = 4;
			ui_g_Leg_L_L2->color = 4;
			ui_g_Leg_L_L3->color = 4;
			ui_g_Leg_L_L4->color = 4;
			
			}
			
		_ui_update_g_Leg_L_0();
			
		
		}	  else if(Update_Systick  == Last_Systick1 + 90){
		
			
	ui_g_Leg_R_R4->start_x =  ui_g_Leg_R_R5->end_x - L1_LINE * (arm_cos_f32(Control_Info.L_Leg_Info.VMC.Phi1-0.15));
  ui_g_Leg_R_R4->start_y =  ui_g_Leg_R_R5->end_y - L1_LINE * (arm_sin_f32(Control_Info.L_Leg_Info.VMC.Phi1-0.15));
 
 ui_g_Leg_R_R1->start_x =   ui_g_Leg_R_R5->start_x - L1_LINE * (arm_cos_f32(Control_Info.L_Leg_Info.VMC.Phi4+0.15));
 ui_g_Leg_R_R1->start_y =   ui_g_Leg_R_R5->start_y - L1_LINE * (arm_sin_f32(Control_Info.L_Leg_Info.VMC.Phi4+0.15));

 ui_g_Leg_R_R2->start_x = 	ui_g_Leg_R_R5->end_x  -( 106 * arm_cos_f32(Control_Info.L_Leg_Info.VMC.Phi2) + L1_LINE * arm_cos_f32(Control_Info.L_Leg_Info.VMC.Phi1-0.15)) ; 
 ui_g_Leg_R_R2->start_y =   ui_g_Leg_R_R5->end_y  -( L1_LINE * arm_sin_f32(Control_Info.L_Leg_Info.VMC.Phi1-0.15) + 106 * arm_sin_f32(Control_Info.L_Leg_Info.VMC.Phi2)); 

 ui_g_Leg_R_R2->end_x = 	  ui_g_Leg_R_R1->start_x;
 ui_g_Leg_R_R2->end_y =     ui_g_Leg_R_R1->start_y;
	
	
 ui_g_Leg_R_R3->end_x =     ui_g_Leg_R_R4->start_x;
 ui_g_Leg_R_R3->end_y =     ui_g_Leg_R_R4->start_y;

 ui_g_Leg_R_R3->start_x =   ui_g_Leg_R_R2->start_x;
 ui_g_Leg_R_R3->start_y =   ui_g_Leg_R_R2->start_y;
			

			if(Control_Info.Leg_Length_Mode == CHASSMIS_LEG_HIGH){

			ui_g_Leg_R_R5->color = 5;
			ui_g_Leg_R_R1->color = 5;
			ui_g_Leg_R_R2->color = 5;
			ui_g_Leg_R_R3->color = 5;
			ui_g_Leg_R_R4->color = 5;			
			
			}else if(Control_Info.Leg_Length_Mode == CHASSMIS_LEG_LOW){
			
			ui_g_Leg_R_R5->color = 3;
			ui_g_Leg_R_R1->color = 3;
			ui_g_Leg_R_R2->color = 3;
			ui_g_Leg_R_R3->color = 3;
			ui_g_Leg_R_R4->color = 3;				
			
			}	 
			
			if(Control_Info.Control_Stool == CHASSMIS_STOOL){
			
			ui_g_Leg_R_R5->color = 6;
			ui_g_Leg_R_R1->color = 6;
			ui_g_Leg_R_R2->color = 6;
			ui_g_Leg_R_R3->color = 6;
			ui_g_Leg_R_R4->color = 6;
			
			}
		
			if(Control_Info.Control_State == CHASSMIS_WEAK){
			
			ui_g_Leg_R_R5->color = 4;
			ui_g_Leg_R_R1->color = 4;
			ui_g_Leg_R_R2->color = 4;
			ui_g_Leg_R_R3->color = 4;
			ui_g_Leg_R_R4->color = 4;
			
			}
			
		ui_update_g_Leg_R() ;
		
			
		}else if(Update_Systick  == Last_Systick1 + 120){
		
		ui_g_Energy_Float_Energy_Float->number = Power_Info.Power_20000J_Sum_Percent *1000;
		
	   ui_update_g_Energy_Float();
		
		}else if(Update_Systick  == Last_Systick1 + 150){
		
			// 1. 将 yaw_offset 从 -180~180 转换为 0~360
			float ui_yaw_angle = Control_Info.Yaw_Err;
			if (ui_yaw_angle < 0)
			{
				ui_yaw_angle += 360.0f;
			}

			// 2. 计算圆弧的中心、起始和结束角度
			float arc_mid = ui_yaw_angle;
			float arc_start = arc_mid - 20.0f;
			float arc_end = arc_mid + 20.0f;

			// 3. 处理角度溢出
			// RoboMaster UI系统通常接受0-65535范围内的角度值
			// 因此我们可以直接使用超过360的角度值
			if (arc_start < 0)
				arc_start += 360.0f;
			if (arc_end >= 360)
				arc_end -= 360.0f;

			// 4. 设置UI组件属性
			ui_g_chassis_dynamic_arc_positive_direction->start_angle = (uint16_t)arc_start;
			ui_g_chassis_dynamic_arc_positive_direction->end_angle = (uint16_t)arc_end;
		
			ui_update_g_chassis_dynamic();
			
		} else if(Update_Systick  == Last_Systick1 + 180){
		
	 if(Referee_System_Info.robot_status.mains_power_chassis_output == 1){
		 
			ui_g_Shoot_CHASSMIS_TEXT_Flag->color  = 2;
		 
		 }else if(Referee_System_Info.robot_status.mains_power_chassis_output == 0){
			 
				ui_g_Shoot_CHASSMIS_TEXT_Flag->color  = 3;
		 
		 }
			ui_update_g_Shoot();
		
		}else if(Update_Systick  == Last_Systick1 + 210){
			
		if(Control_Info.Single_Flag == 1){
		
		ui_g_Shoot_Shoot_line_2->color = 2;
		ui_g_Shoot_Shoot_Line3->color = 2;
		ui_g_Shoot_Shoot_Line_4->color = 2;
		}else{
		
		ui_g_Shoot_Shoot_line_2->color = 6;
		ui_g_Shoot_Shoot_Line3->color = 6;
		ui_g_Shoot_Shoot_Line_4->color = 6;	
		
		}
		
		ui_update_g_Shoot();

		}else if(Update_Systick  == Last_Systick1 + 240){
			
		Last_Systick1 = 0;
		

		}else if(Update_Systick  == Last_Systick1 + 270){
			
		Last_Systick1 = 0;
		

		}
		
		}  
		
	 }
		
		
		
		
		
		
	