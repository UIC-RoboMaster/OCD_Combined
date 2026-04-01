#include "CAN_Task.h"
#include "cmsis_os.h"
#include "Control_Task.h"
#include "motor.h"
#include "bsp_can.h"
#include "remote_control.h"
#include "Vision_Task.h"
#include "Image_Transmission.h"
bool Enable_Flag = 0;
uint8_t Enable_Cnt = 0;
void Init();


void CAN_Task(void const * argument)
{
//DM_Motor_Command(&Pitch_TxFrame,&GIMBAL_PITCH_Motor,Motor_Enable);	
//	osDelay(10);
// DM_Motor_Command(&Yaw_TxFrame,&GIMBAL_YAW_Motor,Motor_Save_Zero_Position);		
//	osDelay(10);
  /* USER CODE BEGIN CAN_Task */
  /* Infinite loop */
  for(;;)
  {
	Init();
		
  //DM_Motor_CAN_TxMessage(&Pitch_TxFrame,&GIMBAL_PITCH_Motor,0,0,0,0,0);
//	DM_Motor_CAN_TxMessage(&Yaw_TxFrame,&GIMBAL_YAW_Motor,0,0,0,0,0);
			

	 Shoot_TxFrame.Data[2] = (uint8_t)(Gimbal_Info.SendValue[0]>>8);
   Shoot_TxFrame.Data[3] = (uint8_t)(Gimbal_Info.SendValue[0]);
	 Shoot_TxFrame.Data[4] = (uint8_t)(Gimbal_Info.SendValue[1]>>8);
   Shoot_TxFrame.Data[5] = (uint8_t)(Gimbal_Info.SendValue[1]);
   USER_CAN_TxMessage(&Shoot_TxFrame);
 
		

	Send2Chassis_TxFrame.Data[0] = (uint8_t)(remote_ctrl.rc_lost<<7|remote_ctrl.rc.s[0]<<5|remote_ctrl.rc.s[1]<<3|Vision_Info.IF_Fire_Accept<<2|remote_ctrl.mouse.press_l<<1|remote_ctrl.mouse.press_r);
	Send2Chassis_TxFrame.Data[1] =  (uint8_t) (remote_ctrl.rc.ch[3]>> 8);
	Send2Chassis_TxFrame.Data[2] =  (uint8_t) (remote_ctrl.rc.ch[3] );
	Send2Chassis_TxFrame.Data[3] =  (uint8_t) (remote_ctrl.key.v  >> 8);
	Send2Chassis_TxFrame.Data[4] =  (uint8_t) (remote_ctrl.key.v );	
	Send2Chassis_TxFrame.Data[5] = (uint8_t)(VT13_Info.RC.Switch<<6|VT13_Info.VT13_lost<<5|Gimbal_Info.Gimbal_Mode<<4|Gimbal_Info.Shoot_Flag<<3|VT13_Info.RC.Trigger<<2|VT13_Info.Mouse.Press_L<<1); 
	Send2Chassis_TxFrame.Data[6] =  (uint8_t) (remote_ctrl.rc.ch[4]>> 8);
	Send2Chassis_TxFrame.Data[7] =  (uint8_t) (remote_ctrl.rc.ch[4] );	
  USER_CAN_TxMessage(&Send2Chassis_TxFrame);
	 
//  Send1Chassis_TxFrame.Data[0] =  (uint8_t) (remote_ctrl.key.v >> 8);
//	Send1Chassis_TxFrame.Data[1] =  (uint8_t) (remote_ctrl.key.v );		

//  USER_CAN_TxMessage(&Send1Chassis_TxFrame);

if(Enable_Flag==1)
{
   DM_Motor_CAN_TxMessage(&Pitch_TxFrame,&GIMBAL_PITCH_Motor,0,0,0,0,Gimbal_Info.Pitch_Output);
	 DM_Motor_CAN_TxMessage(&Yaw_TxFrame,&GIMBAL_YAW_Motor,0,0,0,0,Gimbal_Info.Yaw_Output);

}else{
	
   if( GIMBAL_PITCH_Motor.lost == 1){
			   Enable_Cnt = 30;
			  DM_Motor_Command(&Pitch_TxFrame,&GIMBAL_PITCH_Motor,Motor_Enable);	
			   while(Enable_Cnt > 0) Enable_Cnt--;
			 }
 
    if( GIMBAL_YAW_Motor.lost == 1){
			  Enable_Cnt = 30;
			  DM_Motor_Command(&Yaw_TxFrame,&GIMBAL_YAW_Motor,Motor_Enable);	
			   while(Enable_Cnt > 0) Enable_Cnt--;
		}
		    


}

    osDelay(1);
  }
  /* USER CODE END CAN_Task */
}

void Init(){

  if(GIMBAL_PITCH_Motor.Online_cnt>200){
	     GIMBAL_PITCH_Motor.Online_cnt--;
		   GIMBAL_PITCH_Motor.lost = 0;

			}else{
		   GIMBAL_PITCH_Motor.Online_cnt = 0;
		   GIMBAL_PITCH_Motor.lost = 1;
		  }
        
    if(GIMBAL_YAW_Motor.Online_cnt>200){
	     GIMBAL_YAW_Motor.Online_cnt--;
		   GIMBAL_YAW_Motor.lost = 0;

			}else{
		   GIMBAL_YAW_Motor.Online_cnt = 0;
		   GIMBAL_YAW_Motor.lost = 1;
		  }
	if(GIMBAL_PITCH_Motor.lost + GIMBAL_YAW_Motor.lost==0 ) Enable_Flag = 1;
	else Enable_Flag= 0;

			


}
