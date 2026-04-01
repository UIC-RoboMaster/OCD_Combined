#include "CAN_Task.h"
#include "cmsis_os.h"
#include "Control_Task.h"
#include "motor.h"
#include "bsp_can.h"
#include "remote_control.h"


bool Enable_Flag = 0;
uint8_t Enable_Cnt = 0;
void Init();


void CAN_Task(void const * argument)
{
//DM_Motor_Enable(&Pitch_TxFrame);
//	HAL_Delay(10);
//DM_Motor_Enable(&Yaw_TxFrame);	
//	HAL_Delay(10);
  /* USER CODE BEGIN CAN_Task */
  /* Infinite loop */
  for(;;)
  {
	Init();
		
//  DM_Motor_CAN_Send(&Pitch_TxFrame,0,0,0,0,  Gimbal_Info.Pitch_Output);
//	DM_Motor_CAN_Send(&Yaw_TxFrame,0,0,0,0, Gimbal_Info.Yaw_Output);
			
	 Shoot_TxFrame.Data[0] = (uint8_t)(Gimbal_Info.SendValue[0]>>8);
   Shoot_TxFrame.Data[1] = (uint8_t)(Gimbal_Info.SendValue[0]);
	 Shoot_TxFrame.Data[2] = (uint8_t)(Gimbal_Info.SendValue[1]>>8);
   Shoot_TxFrame.Data[3] = (uint8_t)(Gimbal_Info.SendValue[1]);
	 Shoot_TxFrame.Data[4] = (uint8_t)(Gimbal_Info.SendValue[2]>>8);
   Shoot_TxFrame.Data[5] = (uint8_t)(Gimbal_Info.SendValue[2]);
   USER_CAN_TxMessage(&Shoot_TxFrame);
 
		

	Send2Chassis_TxFrame.Data[0] = (uint8_t)(remote_ctrl.rc_lost<<7|remote_ctrl.rc.s[0]<<5|remote_ctrl.rc.s[1]<<3);
	Send2Chassis_TxFrame.Data[1] =  (uint8_t) (remote_ctrl.rc.ch[3]>> 8);
	Send2Chassis_TxFrame.Data[2] =  (uint8_t) (remote_ctrl.rc.ch[3] );
  Send2Chassis_TxFrame.Data[3] =  (uint8_t) (remote_ctrl.rc.ch[4]>> 8);
	Send2Chassis_TxFrame.Data[4] =  (uint8_t) (remote_ctrl.rc.ch[4] );
	//Send2Chassis_TxFrame.Data[5] = ; 
	Send2Chassis_TxFrame.Data[6] =  (uint8_t) (remote_ctrl.rc.ch[0]>> 8);
	Send2Chassis_TxFrame.Data[7] =  (uint8_t) (remote_ctrl.rc.ch[0] );	
  USER_CAN_TxMessage(&Send2Chassis_TxFrame);
	 



if(Enable_Flag==1)
{
   DM_Motor_CAN_Send(&Pitch_TxFrame,0,0,0,0,Gimbal_Info.Pitch_Output);
	 DM_Motor_CAN_Send(&Yaw_TxFrame,0,0,0,0,Gimbal_Info.Yaw_Output);

}else{
	
   if( GIMBAL_PITCH_Motor[PITCH].lost == 1){
			   Enable_Cnt = 30;
			  DM_Motor_Enable(&Pitch_TxFrame);	
			   while(Enable_Cnt > 0) Enable_Cnt--;
			 }
 
    if( GIMBAL_YAW_Motor[YAW].lost == 1){
			  Enable_Cnt = 30;
			  DM_Motor_Enable(&Yaw_TxFrame);	
			   while(Enable_Cnt > 0) Enable_Cnt--;
		}
		    


}

    osDelay(1);
  }
  /* USER CODE END CAN_Task */
}

void Init(){

  if(GIMBAL_PITCH_Motor[PITCH].Online_cnt>200){
	     GIMBAL_PITCH_Motor[PITCH].Online_cnt--;
		   GIMBAL_PITCH_Motor[PITCH].lost = 0;

			}else{
		   GIMBAL_PITCH_Motor[PITCH].Online_cnt = 0;
		   GIMBAL_PITCH_Motor[PITCH].lost = 1;
		  }
        
    if(GIMBAL_YAW_Motor[YAW].Online_cnt>200){
	     GIMBAL_YAW_Motor[YAW].Online_cnt--;
		   GIMBAL_YAW_Motor[YAW].lost = 0;

			}else{
		   GIMBAL_YAW_Motor[YAW].Online_cnt = 0;
		   GIMBAL_YAW_Motor[YAW].lost = 1;
		  }
	if(GIMBAL_PITCH_Motor[PITCH].lost + GIMBAL_YAW_Motor[YAW].lost==0 ) Enable_Flag = 1;
	else Enable_Flag= 0;

			


}
