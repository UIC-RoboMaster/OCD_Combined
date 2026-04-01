/**
  ******************************************************************************
  * @file           : CAN_Task.c
  * @brief          : CAN task
  * @author         : GrassFam Wang
  * @date           : 2025/1/22
  * @version        : v1.1
  ******************************************************************************
  * @attention      : None
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "cmsis_os.h"
#include "CAN_Task.h"
#include "Control_Task.h"
#include "INS_Task.h"
#include "Motor.h"
#include "bsp_can.h"
#include "Remote_Control.h"
#include "Control_Task.h"
#include "Motor.h"
#include "Referee_System.h"
/* USER CODE BEGIN Header_CAN_Task */
/**
* @brief Function implementing the StartCANTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_CAN_Task */

bool DM_8009_Enable_Flag = 0;
bool GIM_8108_Enable_Flag = 0;
uint8_t Enable_Cnt = 0;

void Init();

 uint8_t *Yaw_Pointer, *Pitch_Pointer , *Roll_Pointer;
  


 void CAN_Task(void const * argument)
{

//	DM_Motor_Command(&FDCAN2_TxFrame,&DM_8009_Motor[0],Motor_Enable);
//		osDelay(100);
//	DM_Motor_Command(&FDCAN2_TxFrame,&DM_8009_Motor[1],Motor_Enable);
//		osDelay(100);
//	DM_Motor_Command(&FDCAN2_TxFrame,&DM_8009_Motor[2],Motor_Enable);
//		osDelay(100);
//	DM_Motor_Command(&FDCAN2_TxFrame,&DM_8009_Motor[3],Motor_Enable);
//		osDelay(100);
	
	
 // DM_Motor_Command(&FDCAN1_TxFrame,&DJI_Yaw_Motor,Motor_Enable);

		DM_Motor_Command(&FDCAN2_TxFrame,&DM_8009_Motor[0],Motor_Save_Zero_Position);
		osDelay(100);
		DM_Motor_Command(&FDCAN2_TxFrame,&DM_8009_Motor[1],Motor_Save_Zero_Position);
		osDelay(100);
		DM_Motor_Command(&FDCAN2_TxFrame,&DM_8009_Motor[2],Motor_Save_Zero_Position);
		osDelay(100);
		DM_Motor_Command(&FDCAN2_TxFrame,&DM_8009_Motor[3],Motor_Save_Zero_Position);
		osDelay(100);


	for(;;)
  {
		
				Init();
		
			Yaw_Pointer   = (uint8_t *)&INS_Info.Yaw_Gyro;
		
		FDCAN1_TxFrame.Header.Identifier = 0x302;
		FDCAN1_TxFrame.Data[0] = (uint8_t)(Referee_System_Info.shoot_data.initial_speed*10.f);
		FDCAN1_TxFrame.Data[1] = (uint8_t)(Referee_System_Info.robot_status.robot_level);
		FDCAN1_TxFrame.Data[2] = * Yaw_Pointer;
		FDCAN1_TxFrame.Data[3] = * (Yaw_Pointer + 1);
		FDCAN1_TxFrame.Data[4] = * (Yaw_Pointer + 2);
		FDCAN1_TxFrame.Data[5] = * (Yaw_Pointer + 3);  
		FDCAN1_TxFrame.Data[6] =(uint8_t)(Control_Info.Robot_Color<<7|Referee_System_Info.robot_status.mains_power_gimbal_output<<6|Control_Info.Small_Buff_Flag<<5|Control_Info.Big_Buff_Flag<<4);
		USER_FDCAN_AddMessageToTxFifoQ(&FDCAN1_TxFrame);
		
		
		
		FDCAN3_TxFrame.Header.Identifier = 0x211;
		FDCAN3_TxFrame.Data[0] = (uint8_t)(Referee_System_Info.robot_status.chassis_power_limit>>8);
		FDCAN3_TxFrame.Data[1] = (uint8_t)(Referee_System_Info.robot_status.chassis_power_limit);	
    FDCAN3_TxFrame.Data[2] = (uint8_t)(Referee_System_Info.power_heat_data.buffer_energy>>8);
    FDCAN3_TxFrame.Data[3] = (uint8_t)(Referee_System_Info.power_heat_data.buffer_energy);
		
		if(Referee_System_Info.robot_status.mains_power_chassis_output ==1&&Control_Info.SuperPower_Flag == 1){
			
    FDCAN3_TxFrame.Data[4] = (uint8_t)(1);
			
		}else if(Referee_System_Info.robot_status.mains_power_chassis_output ==0||Control_Info.SuperPower_Flag == 0){
		
		FDCAN3_TxFrame.Data[4] = (uint8_t)(0);
		
		}
		FDCAN3_TxFrame.Data[5] =Referee_System_Info.game_status.game_progress ;
		
    USER_FDCAN_AddMessageToTxFifoQ(&FDCAN3_TxFrame);	

		
		
			 	if(DM_8009_Enable_Flag == 1 ){
					
		if(Referee_System_Info.robot_status.mains_power_chassis_output ==1){
			

		if(Control_Info.Init.Bagin_Init == 1){
				
			if(Control_Info.Init.IF_Joint_Init == 0){
				
				

			
          FDCAN3_TxFrame.Header.Identifier = 0x200;
					FDCAN3_TxFrame.Data[0] = (int16_t)(0)>>8;
					FDCAN3_TxFrame.Data[1] = (int16_t)(0);
					FDCAN3_TxFrame.Data[2] = (int16_t)(0)>>8;
					FDCAN3_TxFrame.Data[3] = (int16_t)(0);
					FDCAN3_TxFrame.Data[4] = (int16_t)(Control_Info.Tigger_Output[0] )>>8;
	      	FDCAN3_TxFrame.Data[5] = (int16_t)(Control_Info.Tigger_Output[0] );
  				USER_FDCAN_AddMessageToTxFifoQ(&FDCAN3_TxFrame);
			  DM_Motor_CAN_TxMessage(&FDCAN2_TxFrame,&DM_8009_Motor[0],0,0,10.f,2.f,0);		
        DM_Motor_CAN_TxMessage(&FDCAN2_TxFrame,&DM_8009_Motor[1],0,0,10.f,2.f,0);
        DM_Motor_CAN_TxMessage(&FDCAN2_TxFrame,&DM_8009_Motor[2],0,0,10.f,2.f,0);
		    DM_Motor_CAN_TxMessage(&FDCAN2_TxFrame,&DM_8009_Motor[3],0,0,10.f,2.f,0);
			
			}else if(Control_Info.Init.IF_Joint_Init == 1){
				
				if(Control_Info.Init.Yaw_Init.IF_Yaw_Init ==0){
				
					FDCAN3_TxFrame.Header.Identifier = 0x200;					
					FDCAN3_TxFrame.Data[0] = (int16_t)(Control_Info.L_Leg_Info.Moment.T)>>8;
					FDCAN3_TxFrame.Data[1] = (int16_t)(Control_Info.L_Leg_Info.Moment.T);
					FDCAN3_TxFrame.Data[2] = (int16_t)(Control_Info.R_Leg_Info.Moment.T)>>8;
					FDCAN3_TxFrame.Data[3] = (int16_t)(Control_Info.R_Leg_Info.Moment.T);
					FDCAN3_TxFrame.Data[4] = (int16_t)(Control_Info.Tigger_Output[0] )>>8;
	      	FDCAN3_TxFrame.Data[5] = (int16_t)(Control_Info.Tigger_Output[0] );
  				USER_FDCAN_AddMessageToTxFifoQ(&FDCAN3_TxFrame);
					DM_Motor_CAN_TxMessage(&FDCAN2_TxFrame,&DM_8009_Motor[0],0,0,0,0,0);		
				  DM_Motor_CAN_TxMessage(&FDCAN2_TxFrame,&DM_8009_Motor[1],0,0,0,0,0);
					DM_Motor_CAN_TxMessage(&FDCAN2_TxFrame,&DM_8009_Motor[2],0,0,0,0,0);
				  DM_Motor_CAN_TxMessage(&FDCAN2_TxFrame,&DM_8009_Motor[3],0,0,0,0,0);
				
				}else if(Control_Info.Init.Yaw_Init.IF_Yaw_Init ==1){
					
					if(Control_Info.Init.Balance_Init.IF_Balance_Init == 0){
					
					FDCAN3_TxFrame.Header.Identifier = 0x200;
					FDCAN3_TxFrame.Data[0] = (int16_t)(0)>>8;
					FDCAN3_TxFrame.Data[1] = (int16_t)(0);
					FDCAN3_TxFrame.Data[2] = (int16_t)(0)>>8;
					FDCAN3_TxFrame.Data[3] = (int16_t)(0);
					FDCAN3_TxFrame.Data[4] = (int16_t)(Control_Info.Tigger_Output[0] )>>8;
	      	FDCAN3_TxFrame.Data[5] = (int16_t)(Control_Info.Tigger_Output[0] );
  				USER_FDCAN_AddMessageToTxFifoQ(&FDCAN3_TxFrame);
					DM_Motor_CAN_TxMessage(&FDCAN2_TxFrame,&DM_8009_Motor[0],0,0,0,0,0);		
				  DM_Motor_CAN_TxMessage(&FDCAN2_TxFrame,&DM_8009_Motor[1],0,0,0,0,0);
					DM_Motor_CAN_TxMessage(&FDCAN2_TxFrame,&DM_8009_Motor[2],0,0,0,0,0);
				  DM_Motor_CAN_TxMessage(&FDCAN2_TxFrame,&DM_8009_Motor[3],0,0,0,0,0);
					
					}else if(Control_Info.Init.Balance_Init.IF_Balance_Init == 1){
				
				   if(Control_Info.Control_State == CHASSIS_BALANCE){
		
					
					if(Control_Info.Control_Stool_Flag == 1){
					
					
						FDCAN3_TxFrame.Header.Identifier = 0x200;
					FDCAN3_TxFrame.Data[0] = (int16_t)(Control_Info.Small_Stool.Output[0])>>8;
					FDCAN3_TxFrame.Data[1] = (int16_t)(Control_Info.Small_Stool.Output[0]);
					FDCAN3_TxFrame.Data[2] = (int16_t)(Control_Info.Small_Stool.Output[1])>>8;
					FDCAN3_TxFrame.Data[3] = (int16_t)(Control_Info.Small_Stool.Output[1]);				
					FDCAN3_TxFrame.Data[4] = (int16_t)(Control_Info.Tigger_Output[0] )>>8;
	      	FDCAN3_TxFrame.Data[5] = (int16_t)(Control_Info.Tigger_Output[0] );
						USER_FDCAN_AddMessageToTxFifoQ(&FDCAN3_TxFrame);
						
			if(Control_Info.Drill_hole_Flag == 1){
						
		if ((DJI_Yaw_Motor.Data.Position > 0.f && DJI_Yaw_Motor.Data.Position < PI / 2) || (DJI_Yaw_Motor.Data.Position > -PI / 2 && DJI_Yaw_Motor.Data.Position < 0.f))
			{
				DM_Motor_CAN_TxMessage(&FDCAN2_TxFrame,&DM_8009_Motor[0],-0.f,0,20.f,2.f,0);		
        DM_Motor_CAN_TxMessage(&FDCAN2_TxFrame,&DM_8009_Motor[1], 0.5f,0,20.f,2.f,0);
        DM_Motor_CAN_TxMessage(&FDCAN2_TxFrame,&DM_8009_Motor[2], 0,0,20.f,2.f,0);
		    DM_Motor_CAN_TxMessage(&FDCAN2_TxFrame,&DM_8009_Motor[3],-0.5f,0,20.f,2.f,0);
				
			}else if((DJI_Yaw_Motor.Data.Position > PI / 2 && DJI_Yaw_Motor.Data.Position < PI) || (DJI_Yaw_Motor.Data.Position < -PI / 2 && DJI_Yaw_Motor.Data.Position > -PI)){
	

			
			  DM_Motor_CAN_TxMessage(&FDCAN2_TxFrame,&DM_8009_Motor[0],-0.5f,0,20.f,2.f,0);		
        DM_Motor_CAN_TxMessage(&FDCAN2_TxFrame,&DM_8009_Motor[1], 0,0,20.f,2.f,0);
        DM_Motor_CAN_TxMessage(&FDCAN2_TxFrame,&DM_8009_Motor[2], 0.5f,0,20.f,2.f,0);
		    DM_Motor_CAN_TxMessage(&FDCAN2_TxFrame,&DM_8009_Motor[3],-0,0,20.f,2.f,0);	
			
			}
		}else if(Control_Info.Drill_hole_Flag == 0){
		
				DM_Motor_CAN_TxMessage(&FDCAN2_TxFrame,&DM_8009_Motor[0],-Control_Info.DM_Possion,0,10.f,2.f,0);		
        DM_Motor_CAN_TxMessage(&FDCAN2_TxFrame,&DM_8009_Motor[1], Control_Info.DM_Possion,0,10.f,2.f,0);
        DM_Motor_CAN_TxMessage(&FDCAN2_TxFrame,&DM_8009_Motor[2], Control_Info.DM_Possion,0,10.f,2.f,0);
		    DM_Motor_CAN_TxMessage(&FDCAN2_TxFrame,&DM_8009_Motor[3],-Control_Info.DM_Possion,0,10.f,2.f,0);
		
		}
					
					}else{
						
		if(Control_Info.Climb.Climb_Flag == 1){
		
					FDCAN3_TxFrame.Header.Identifier = 0x200;					
					FDCAN3_TxFrame.Data[0] = (int16_t)(0)>>8;
					FDCAN3_TxFrame.Data[1] = (int16_t)(0);
					FDCAN3_TxFrame.Data[2] = (int16_t)(0)>>8;
					FDCAN3_TxFrame.Data[3] = (int16_t)(0);
					FDCAN3_TxFrame.Data[4] = (int16_t)(Control_Info.Tigger_Output[0] )>>8;
	      	FDCAN3_TxFrame.Data[5] = (int16_t)(Control_Info.Tigger_Output[0] );
  				USER_FDCAN_AddMessageToTxFifoQ(&FDCAN3_TxFrame);
				DM_Motor_CAN_TxMessage(&FDCAN2_TxFrame,&DM_8009_Motor[0],-0.f,0,7.f,2.f,0);		
        DM_Motor_CAN_TxMessage(&FDCAN2_TxFrame,&DM_8009_Motor[1], 0.f,0,7.f,2.f,0);
        DM_Motor_CAN_TxMessage(&FDCAN2_TxFrame,&DM_8009_Motor[2], 0.f,0,7.f,2.f,0);
		    DM_Motor_CAN_TxMessage(&FDCAN2_TxFrame,&DM_8009_Motor[3],-0.f,0,7.f,2.f,0);
		
		
		
		}else{
						
					FDCAN3_TxFrame.Header.Identifier = 0x200;					
					FDCAN3_TxFrame.Data[0] = (int16_t)(Control_Info.L_Leg_Info.Moment.T)>>8;
					FDCAN3_TxFrame.Data[1] = (int16_t)(Control_Info.L_Leg_Info.Moment.T);
					FDCAN3_TxFrame.Data[2] = (int16_t)(Control_Info.R_Leg_Info.Moment.T)>>8;
					FDCAN3_TxFrame.Data[3] = (int16_t)(Control_Info.R_Leg_Info.Moment.T);
					FDCAN3_TxFrame.Data[4] = (int16_t)(Control_Info.Tigger_Output[0] )>>8;
	      	FDCAN3_TxFrame.Data[5] = (int16_t)(Control_Info.Tigger_Output[0] );
  				USER_FDCAN_AddMessageToTxFifoQ(&FDCAN3_TxFrame);
					DM_Motor_CAN_TxMessage(&FDCAN2_TxFrame,&DM_8009_Motor[0],0,0,0,0,Control_Info.L_Leg_Info.SendValue.T1);		
				  DM_Motor_CAN_TxMessage(&FDCAN2_TxFrame,&DM_8009_Motor[1],0,0,0,0,Control_Info.L_Leg_Info.SendValue.T2);
					DM_Motor_CAN_TxMessage(&FDCAN2_TxFrame,&DM_8009_Motor[2],0,0,0,0,Control_Info.R_Leg_Info.SendValue.T2);
				  DM_Motor_CAN_TxMessage(&FDCAN2_TxFrame,&DM_8009_Motor[3],0,0,0,0,Control_Info.R_Leg_Info.SendValue.T1);
							
		       }
					}
				 }
			 }
		 }
	 }	
		 
  }else{
		
		
		if(Control_Info.Fall.Flag == 1){
			
				    FDCAN3_TxFrame.Header.Identifier = 0x200;
					  FDCAN3_TxFrame.Data[0] = (uint16_t)(0)>>8;
					  FDCAN3_TxFrame.Data[1] = (uint16_t)(0);
					  FDCAN3_TxFrame.Data[2] = (uint16_t)(0)>>8;
					  FDCAN3_TxFrame.Data[3] = (uint16_t)(0);
			  		FDCAN3_TxFrame.Data[4] = (int16_t)(Control_Info.Tigger_Output[0] )>>8;
	        	FDCAN3_TxFrame.Data[5] = (int16_t)(Control_Info.Tigger_Output[0] );
  		  		USER_FDCAN_AddMessageToTxFifoQ(&FDCAN3_TxFrame);
				    DM_Motor_CAN_TxMessage(&FDCAN2_TxFrame,&DM_8009_Motor[0],0,0,10.f,2.f,0);		
		     	  DM_Motor_CAN_TxMessage(&FDCAN2_TxFrame,&DM_8009_Motor[1],0,0,10.f,2.f,0);
			      DM_Motor_CAN_TxMessage(&FDCAN2_TxFrame,&DM_8009_Motor[2],0,0,10.f,2.f,0);
	          DM_Motor_CAN_TxMessage(&FDCAN2_TxFrame,&DM_8009_Motor[3],0,0,10.f,2.f,0);
			
			}else{
				
				if(Control_Info.Control_State == CHASSMIS_WEAK){
				
					if(Control_Info.L_Leg_Info.VMC.L0<0.12f&&Control_Info.R_Leg_Info.VMC.L0<0.12f){
					
					FDCAN3_TxFrame.Header.Identifier = 0x200;
					FDCAN3_TxFrame.Data[0] = (int16_t)(0)>>8;
					FDCAN3_TxFrame.Data[1] = (int16_t)(0);
					FDCAN3_TxFrame.Data[2] = (int16_t)(0)>>8;
					FDCAN3_TxFrame.Data[3] = (int16_t)(0);
					FDCAN3_TxFrame.Data[4] = (int16_t)(0 )>>8;
	      	FDCAN3_TxFrame.Data[5] = (int16_t)(0 );
  				USER_FDCAN_AddMessageToTxFifoQ(&FDCAN3_TxFrame);
					DM_Motor_CAN_TxMessage(&FDCAN2_TxFrame,&DM_8009_Motor[0],0,0,0,0,0);		
				  DM_Motor_CAN_TxMessage(&FDCAN2_TxFrame,&DM_8009_Motor[1],0,0,0,0,0);
					DM_Motor_CAN_TxMessage(&FDCAN2_TxFrame,&DM_8009_Motor[2],0,0,0,0,0);
				  DM_Motor_CAN_TxMessage(&FDCAN2_TxFrame,&DM_8009_Motor[3],0,0,0,0,0);					
					
					
					
					}else{
					
					  FDCAN3_TxFrame.Header.Identifier = 0x200;
					  FDCAN3_TxFrame.Data[0] = (uint16_t)(0)>>8;
					  FDCAN3_TxFrame.Data[1] = (uint16_t)(0);
					  FDCAN3_TxFrame.Data[2] = (uint16_t)(0)>>8;
					  FDCAN3_TxFrame.Data[3] = (uint16_t)(0);
					FDCAN3_TxFrame.Data[4] = (int16_t)(0 )>>8;
	      	FDCAN3_TxFrame.Data[5] = (int16_t)(0 );
  				USER_FDCAN_AddMessageToTxFifoQ(&FDCAN3_TxFrame);
//				DM_Motor_CAN_TxMessage(&FDCAN2_TxFrame,&DM_8009_Motor[0],-Control_Info.DM_Possion,0,10.f,2.f,0);		
//        DM_Motor_CAN_TxMessage(&FDCAN2_TxFrame,&DM_8009_Motor[1], Control_Info.DM_Possion,0,10.f,2.f,0);
//        DM_Motor_CAN_TxMessage(&FDCAN2_TxFrame,&DM_8009_Motor[2], Control_Info.DM_Possion,0,10.f,2.f,0);
//		    DM_Motor_CAN_TxMessage(&FDCAN2_TxFrame,&DM_8009_Motor[3],-Control_Info.DM_Possion,0,10.f,2.f,0);
						
			  DM_Motor_CAN_TxMessage(&FDCAN2_TxFrame,&DM_8009_Motor[0],-0,0,10.f,2.f,0);		
        DM_Motor_CAN_TxMessage(&FDCAN2_TxFrame,&DM_8009_Motor[1], 0,0,10.f,2.f,0);
        DM_Motor_CAN_TxMessage(&FDCAN2_TxFrame,&DM_8009_Motor[2], 0,0,10.f,2.f,0);
		    DM_Motor_CAN_TxMessage(&FDCAN2_TxFrame,&DM_8009_Motor[3],-0,0,10.f,2.f,0);

					}
				}
			

				
			}
	
					 
	
	}
}else{

				    FDCAN3_TxFrame.Header.Identifier = 0x200;
					FDCAN3_TxFrame.Data[0] = (uint16_t)(0)>>8;
					FDCAN3_TxFrame.Data[1] = (uint16_t)(0);
					FDCAN3_TxFrame.Data[2] = (uint16_t)(0)>>8;
					FDCAN3_TxFrame.Data[3] = (uint16_t)(0);
					FDCAN3_TxFrame.Data[4] = (int16_t)(0 )>>8;
	      	FDCAN3_TxFrame.Data[5] = (int16_t)(0);
  				USER_FDCAN_AddMessageToTxFifoQ(&FDCAN3_TxFrame);
					
					 	DM_Motor_CAN_TxMessage(&FDCAN2_TxFrame,&DM_8009_Motor[0],0,0,0,0,0);		
					  DM_Motor_CAN_TxMessage(&FDCAN2_TxFrame,&DM_8009_Motor[1],0,0,0,0,0);
					  DM_Motor_CAN_TxMessage(&FDCAN2_TxFrame,&DM_8009_Motor[2],0,0,0,0,0);
				    DM_Motor_CAN_TxMessage(&FDCAN2_TxFrame,&DM_8009_Motor[3],0,0,0,0,0);

	}
		}else{



	         if(DM_8009_Motor[0].lost ==1){
											
												Enable_Cnt = 30;
											DM_Motor_Command(&FDCAN2_TxFrame,&DM_8009_Motor[0],Motor_Enable);
												while(Enable_Cnt > 0) Enable_Cnt--;
											
											}
												if(DM_8009_Motor[1].lost ==1){
											
												Enable_Cnt = 30;
											DM_Motor_Command(&FDCAN2_TxFrame,&DM_8009_Motor[1],Motor_Enable);
												while(Enable_Cnt > 0) Enable_Cnt--;
											
											}
													if(DM_8009_Motor[2].lost ==1){
											
												Enable_Cnt = 30;
											DM_Motor_Command(&FDCAN2_TxFrame,&DM_8009_Motor[2],Motor_Enable);
												while(Enable_Cnt > 0) Enable_Cnt--;
											
											}
														if(DM_8009_Motor[3].lost ==1){
											
												Enable_Cnt = 30;
										DM_Motor_Command(&FDCAN2_TxFrame,&DM_8009_Motor[3],Motor_Enable);
												while(Enable_Cnt > 0) Enable_Cnt--;
											
											}

}
		
		osDelay(1);
 	} 
	
	

	
}

void Init(){
			
			if(DM_8009_Motor[0].Oline_cnt>200){
			
			DM_8009_Motor[0].Oline_cnt--;
			DM_8009_Motor[0].lost = 0;
			
			}else
			{
			
			DM_8009_Motor[0].Oline_cnt = 0;
			DM_8009_Motor[0].lost = 1;	
			
			}
			
						if(DM_8009_Motor[1].Oline_cnt>200){
			
			DM_8009_Motor[1].Oline_cnt--;
			DM_8009_Motor[1].lost = 0;
			
			}else
			{
			
			DM_8009_Motor[1].Oline_cnt = 0;
			DM_8009_Motor[1].lost = 1;	
			
			}
			
						if(DM_8009_Motor[2].Oline_cnt>200){
			
			DM_8009_Motor[2].Oline_cnt--;
			DM_8009_Motor[2].lost = 0;
			
			}else
			{
			
			DM_8009_Motor[2].Oline_cnt = 0;
			DM_8009_Motor[2].lost = 1;	
			
			}
			
						if(DM_8009_Motor[3].Oline_cnt>200){
			
			DM_8009_Motor[3].Oline_cnt--;
			DM_8009_Motor[3].lost = 0;
			
			}else
			{
			
			DM_8009_Motor[3].Oline_cnt = 0;
			DM_8009_Motor[3].lost = 1;	
			
			}

			
			
			
			
			if(DM_8009_Motor[0].lost + DM_8009_Motor[1].lost + DM_8009_Motor[2].lost + DM_8009_Motor[3].lost ==0){
			
			DM_8009_Enable_Flag = 1;
			
			}else DM_8009_Enable_Flag = 0;

			

}


