/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "Control_Task.h"
#include "cmsis_os.h"
#include "INS_Task.h"
#include "Control_Task.h"
#include "bsp_uart.h"
#include "Remote_Control.h"
#include "PID.h"
#include "Motor.h"
#include "bsp_can.h"
#include "config.h"
#include "arm_math.h"
#include "Q_math.h"
#include "RLS.h"
#include "Referee_System.h"
#define Transform_Angle 0.0439453125 // 转化为角度值
#define R 0.135
#define sin45 0.70710678118654752440084436210485
float aww = 0;
static int i = 0;
float start;
float aba;
float shooter_17mm_1_barrel_heat;

static void Control_Init(Chassis_Info_Typedef *Chassis_Info);
static void Control_Mode(Chassis_Info_Typedef *Chassis_Info);
static void Chassis_Cal(Chassis_Info_Typedef *Chassis_Info);
static void Control_Measure_Update(Chassis_Info_Typedef *Chassis_Info);
static void Control_Target_Update(Chassis_Info_Typedef *Chassis_Info);
static void Control(Chassis_Info_Typedef *Chassis_Info);
static void Control_Info_Update(Chassis_Info_Typedef *Chassis_Info);
static void Power_Ctrl(void);
static void Fire_Ctrl(void);
static void Stop_Detection(void);
static float Fast_InverseSqrt_t(float x);
static void Revival_Calibration(void);
static void Control_SuperCap_Mode_Update(Control_Info_Typedef *Control_Info);
	
// 变量声明
LowPassFilter1p_Info_TypeDef LPF_ChassisPower;
LowPassFilter1p_Info_TypeDef LPF_Motor[4];
Control_Info_Typedef Control_Info;
Chassis_Info_Typedef Chassis_Info;
REMOTO_CTRL_Typedef REMOTO_CTRL;
Gimbal_Typedef Gimbal;
Power_Ctrl_Typedef PowerCtrl_Info[2];
UART_Typedef UART;
RLS_Info_TypeDef RLS_Power_Info;
Shoot_Info_Typedef Shoot_Info;

PID_Info_TypeDef PID_Yaw_KeyBoard[2];
PID_Info_TypeDef PID_Yaw_Vision[2];
PID_Info_TypeDef Follow_PID[2];
PID_Info_TypeDef PID_Chassis[4];
PID_Info_TypeDef PID_Chassis_angle[4];
PID_Info_TypeDef PID_Chassis_angle_v[4];
PID_Info_TypeDef PID_Chassis_velocity[4];
PID_Info_TypeDef PID_Chassis_Cal[4];
PID_Info_TypeDef PID_Chassis_Cal_V[4];
PID_Info_TypeDef PID_Shoot;
PID_Info_TypeDef PID_Shoot_Back;
PID_Info_TypeDef PID_Auto;
PID_Info_TypeDef PID_Buffer;

float Vx=0;
float Vy=0;

//                                  KP   KI   KD  Alpha Deadband  I_MAX   Output_MAX
static float PID_Yaw_KeyBoard_Angle_Param[7] = {-15.f, 0.f, 0.f, 0.0f,0.0f, 0.0f, 2000.f};
static float PID_Yaw_KeyBoard_Velocity_Param[7] = {180.f, 2.f, 1.0f, 0.0f, 0.0f, 200.f, 10000.f};

static float PID_Yaw_Vision_Angle_Param[7] = {-35.f, 0.f, 0.f, 0.0f, 0.0f, 100.0f, 400.f};  //47
static float PID_Yaw_Vision_Velocity_Param[7] = {205.f, 0.2f, 2.0f, 0.5f,0.0f, 1000.0f, 15000.f}; //225   

//static float PID_Yaw_Vision_Angle_Param[7] = {-38.f, 0.f, 0.f, 0.0f, 0.0f, 100.0f, 800.f};  //47
//static float PID_Yaw_Vision_Velocity_Param[7] = {225.f, 0.5f, 4.0f, 0.5f,0.0f, 1000.0f, 16000.f}; //225

static float PID_Chassis_Cal_Param[2][7] = {
	[0] = {15.f, 0.f, 0.0f, 0.f, 0.f, 0.f, 4000.f},	 // 角度
	[1] = {40.f, 0.f, 10.f, 0.f, 0.f, 1000.f, 9000.f}, // 角度外环
};
static float Chassis_pid_Param[4][7] = {
	[0] = {62.f, 0.f, 0.f, 0.f, 0.0f,1.f, 8000.f},  // 角度
	[1] = {20.f, 0.f, 0.f, 0.f, 0.0f, 10.f, 8000.f}, // 角度外环
	[2] = {15.f, 0.0f, 0.0f, 0.f, 0.0f, 1000.f, 10000.f}, // 速度
};


static float Follow_PID_Param[2][7] = {
	[0] = {8.f, 0.f, 0.1f,0.0f, 0.f, 100.f, 600.f},
	[1] = {-24.f, 0.f, 0.f,0.0f ,0.f, 0.f, 3000.f}};

static float PID_Shoot_Param[7] = {13.f, 0.02f, 4.0f, 0.f, 0.f, 10.f, 10000.f}; // 拨弹盘
static float PID_Shoot_Back_Param[7] = {10.f, 0.01f, 0.0f, 0.f, 0.f, 10.f, 8500.f};

static float PID_Auto_Param[7] = {250.f, 0.f, 0.1f, 0.f, 0.f, 100.f, 8000.f}; 

static float PID_Buffer_Param[7] = {3,0,0,0,0,0,60};
Control_Info_Typedef Control_Info;
TickType_t Control_Task_SysTick = 0;
void Control_Task(void const *argument)
{
	/* USER CODE BEGIN Control_Task */

	Control_Init(&Chassis_Info);

	/* Infinite loop */
	for (;;)
	{

		Control_Task_SysTick = osKernelSysTick();
		Control_Mode(&Chassis_Info);
		Chassis_Cal(&Chassis_Info);
		Control_Measure_Update(&Chassis_Info);
		Control_Target_Update(&Chassis_Info);
		Fire_Ctrl();
		Stop_Detection();
		Revival_Calibration();	
		Control(&Chassis_Info);
		Control_Info_Update(&Chassis_Info);
			 Chassis_Info.Supercap.Mode = 1;

 if ((Chassis_Info.trigger.need_trigger == 2)&&(Referee_System_Info.game_status.game_progress ==4)) {
	 Control_SuperCap_Mode_Update(&Control_Info);
			 Power_Ctrl();
 }

		//USART_Vofa_Justfloat_Transmit(MiniPc_Receive_Auto.Vision_Yaw,YAW_Motor.Data.Angle,0); // 测试用
		osDelay(1);
	}
}
/* USER CODE END Control_Task */
static void Control_Init(Chassis_Info_Typedef *Chassis_Info){
LowPassFilter1p_Init(&LPF_ChassisPower,0.7);
	
	PID_Init(&PID_Yaw_KeyBoard[0], PID_POSITION, PID_Yaw_KeyBoard_Angle_Param);
	PID_Init(&PID_Yaw_KeyBoard[1], PID_POSITION, PID_Yaw_KeyBoard_Velocity_Param);

	PID_Init(&PID_Yaw_Vision[0], PID_POSITION, PID_Yaw_Vision_Angle_Param);
	PID_Init(&PID_Yaw_Vision[1], PID_POSITION, PID_Yaw_Vision_Velocity_Param);

	PID_Init(&Follow_PID[0], PID_POSITION, Follow_PID_Param[0]);
	PID_Init(&Follow_PID[1], PID_POSITION, Follow_PID_Param[1]);

	PID_Init(&PID_Shoot, PID_POSITION, PID_Shoot_Param);
  PID_Init(&PID_Shoot_Back, PID_POSITION, PID_Shoot_Back_Param);
	
	PID_Init(&PID_Auto, PID_POSITION, PID_Auto_Param);

	PID_Init(&PID_Buffer,PID_POSITION,PID_Buffer_Param);
	
	Chassis_Info->Power_Max = 100;
	Shoot_Info.Shoot.Shoot_Grap = 0;
	Shoot_Info.Shoot.Shoot_DP = 20.0f;
	Shoot_Info.HeatCtrl.ShootTime = 0;
	Shoot_Info.HeatCtrl.BulletHeat17 = 10.0f;
	Control_Info.Symbol.Power_Up_Retain = 0;

	for (i = 0; i < 4; i++){
		PID_Init(&PID_Chassis_angle[i], PID_POSITION, Chassis_pid_Param[0]);
		PID_Init(&PID_Chassis_angle_v[i], PID_POSITION, Chassis_pid_Param[1]);
		PID_Init(&PID_Chassis_velocity[i], PID_POSITION, Chassis_pid_Param[2]);
		PID_Init(&PID_Chassis_Cal[i], PID_POSITION, PID_Chassis_Cal_Param[0]);
		PID_Init(&PID_Chassis_Cal_V[i], PID_POSITION, PID_Chassis_Cal_Param[1]);
		Chassis_Info->trigger.K[i] =1;
		LPF_Motor[i].Alpha=0.1;
	}
	
	  PowerCtrl_Info[0].K3 = 3;
    PowerCtrl_Info[0].Err_Lower = 0.01;
    PowerCtrl_Info[0].Err_Upper = 50;
    PowerCtrl_Info[1].K3 = 3.5;
    PowerCtrl_Info[1].Err_Lower = 0.001;
    PowerCtrl_Info[1].Err_Upper = 500;
	
	RLS_Init(&RLS_Power_Info, 4, 1, 0.99999, 1e-5);
//	fp32 a = 1.23e-07;						 // k1
//	fp32 k2 = 1.453e-07;	
    RLS_Power_Info.Data.W[0] = 1.453e-07;	   // 0.186395392;    // 0.175686687;//0.163528457;   // 0.0439663775;
    RLS_Power_Info.Data.W[1] = 1.23e-07; // 1.02327049e-05; // 3.57104509e-05;//4.77751246e-5; // 3.05288704e-05;
    RLS_Power_Info.Data.W[2] =  1.453e-07;	    // 0.266296327;
    RLS_Power_Info.Data.W[3] = 1.23e-07;
	
	start = 0;
}

static void Control_Mode(Chassis_Info_Typedef *Chassis_Info){
	if(Referee_System_Info.robot_status.mains_power_gimbal_output == 0){
		Control_Info.Symbol.Power_Up_Retain = 0;
	}
	
	// 判断是否需要进行校准
	for (int i = 0; i < 4; i++){
		if ((Chassis_Info->trigger.Calibrate_State[0] == 1) && (Chassis_Info->trigger.Calibrate_State[1] == 1) && (Chassis_Info->trigger.Calibrate_State[2] == 1) && (Chassis_Info->trigger.Calibrate_State[3] == 1))
{
			Chassis_Info->trigger.need_trigger = 2; // 不需要校准
		}
		else{
			Chassis_Info->trigger.need_trigger = 1; // 需要校准
		}
	}
	


	// 模式选择
	if (REMOTO_CTRL.rc_lost == 1){
		Control_Info.Control_Mode = Off;   		
	}
	if ((REMOTO_CTRL.rc_lost == 1)&&(Referee_System_Info.game_status.game_progress ==4)){
				Control_Info.Control_Mode = Auto; 
	}
	
	
	else{
		switch (REMOTO_CTRL.rc.s[0]){
		case 1: // 第一位为1的情况
			switch (REMOTO_CTRL.rc.s[1]){
			case 1:
				Control_Info.Control_Mode = Auto;
				break; // 导航加自瞄
			case 2:
				Control_Info.Control_Mode = Chassis_Auto;
				break; // 底盘导航 (包括P轴)
			case 3:
				Control_Info.Control_Mode = Spin_Vision;
				break; // 自瞄
			default:
				Control_Info.Control_Mode = Off;
				break;
			}
			break;

		case 2: // 第一位为2的情况
			switch (REMOTO_CTRL.rc.s[1]){
			case 1:
				Control_Info.Control_Mode = Shoot;
				break;
			case 2:
				Control_Info.Control_Mode = Off;
				break; // 底盘和云台都失能
			case 3:
				Control_Info.Control_Mode = Vision;
				break; //  
			default:
				Control_Info.Control_Mode = Off;
				break;
			}
			break;

		case 3: // 第一位为3的情况
			switch (REMOTO_CTRL.rc.s[1]){
			case 1:
				Control_Info.Control_Mode = Spin;
				break;
			case 2:
				Control_Info.Control_Mode = Chassis_Off;
				break;
			case 3:
				Control_Info.Control_Mode = Follow;
				break; 
			default:
				Control_Info.Control_Mode = Off;
				break;
			}
			break;
		default:
			Control_Info.Control_Mode = Off;
			break;
		}
	}
}

static void Chassis_Cal(Chassis_Info_Typedef *Chassis_Info){
	if (Chassis_Info->trigger.now_state[0] == 0 && Chassis_Info->trigger.last_state[0] == 1){
		Chassis_Info->trigger.Grab[0][0] += 1;
		Chassis_Info->trigger.Chassis_Angle_now[0] = Motor_Course[0].Data.Angle;
	}
	if (Chassis_Info->trigger.now_state[1] == 0 && Chassis_Info->trigger.last_state[1] == 1){
		Chassis_Info->trigger.Grab[0][1] += 1;
		Chassis_Info->trigger.Chassis_Angle_now[1] = Motor_Course[1].Data.Angle;
	}

	if (Chassis_Info->trigger.now_state[2] == 0 && Chassis_Info->trigger.last_state[2] == 1){
		Chassis_Info->trigger.Grab[0][2] += 1;
		Chassis_Info->trigger.Chassis_Angle_now[2] = Motor_Course[2].Data.Angle;
	}

	
	if (Chassis_Info->trigger.now_state[3] == 0 && Chassis_Info->trigger.last_state[3] == 1){
		Chassis_Info->trigger.Grab[0][3] += 1;
		Chassis_Info->trigger.Chassis_Angle_now[3] = Motor_Course[3].Data.Angle;
	}
	
	//**********************************//
	//**********************************//
	
	if (Chassis_Info->trigger.now_state[0] == 1 && Chassis_Info->trigger.last_state[0] == 0){
		Chassis_Info->trigger.Grab[1][0] += 1;
		Chassis_Info->trigger.Chassis_Angle_last[0] = Motor_Course[0].Data.Angle;
		Chassis_Info->trigger.Chassis_Angle_average[0][0] = (Chassis_Info->trigger.Chassis_Angle_now[0] + Chassis_Info->trigger.Chassis_Angle_last[0]) * 0.5;
	}
	if (Chassis_Info->trigger.now_state[1] == 1 && Chassis_Info->trigger.last_state[1] == 0){
		Chassis_Info->trigger.Grab[1][1] += 1;
		Chassis_Info->trigger.Chassis_Angle_last[1] = Motor_Course[1].Data.Angle;
		Chassis_Info->trigger.Chassis_Angle_average[0][1] = (Chassis_Info->trigger.Chassis_Angle_now[1] + Chassis_Info->trigger.Chassis_Angle_last[1]) * 0.5;
	}
	if (Chassis_Info->trigger.now_state[2] == 1 && Chassis_Info->trigger.last_state[2] == 0){
		Chassis_Info->trigger.Grab[1][2] += 1;
		Chassis_Info->trigger.Chassis_Angle_last[2] = Motor_Course[2].Data.Angle;
		Chassis_Info->trigger.Chassis_Angle_average[0][2] = (Chassis_Info->trigger.Chassis_Angle_now[2] + Chassis_Info->trigger.Chassis_Angle_last[2]) * 0.5;
	}
	if (Chassis_Info->trigger.now_state[3] == 1 && Chassis_Info->trigger.last_state[3] == 0){
		Chassis_Info->trigger.Grab[1][3] += 1;
		Chassis_Info->trigger.Chassis_Angle_last[3] = Motor_Course[3].Data.Angle;
		Chassis_Info->trigger.Chassis_Angle_average[0][3] = (Chassis_Info->trigger.Chassis_Angle_now[3] + Chassis_Info->trigger.Chassis_Angle_last[3]) * 0.5;
	}
	
	for (i = 0; i < 4; i++){
		Chassis_Info->trigger.Error[i] = Chassis_Info->trigger.Chassis_Angle_average[2][i] - Motor_Course[i].Data.Angle;
		if ((Chassis_Info->trigger.Grab[0][i] > 1) && (Chassis_Info->trigger.Grab[1][i] > 1)){
			Chassis_Info->trigger.Chassis_Angle_average[1][i] = (Chassis_Info->trigger.Chassis_Angle_now[i] + Chassis_Info->trigger.Chassis_Angle_last[i]) * 0.5;
			if (Chassis_Info->trigger.need_trigger == 1){
				Chassis_Info->trigger.Chassis_Angle_average[2][i] = ((Chassis_Info->trigger.Chassis_Angle_average[0][i] + Chassis_Info->trigger.Chassis_Angle_average[1][i]) * 0.5) - 3.0f;
			}
			PID_Calculate(&PID_Chassis_Cal[i], Chassis_Info->trigger.Chassis_Angle_average[2][i], Motor_Course[i].Data.Angle);
			PID_Calculate(&PID_Chassis_Cal_V[i], PID_Chassis_Cal[i].Output, Motor_Course[i].Data.Velocity);
			Chassis_Info->trigger.Calibrate_State[i] = 1;
		}
		else{
			if (Chassis_Info->trigger.Grab[1][i] < 1){
				Chassis_Info->trigger.Chassis_Angle[i] = 100;
				PID_Calculate(&PID_Chassis_Cal[i], Chassis_Info->trigger.Chassis_Angle[i], 0);
				PID_Calculate(&PID_Chassis_Cal_V[i], PID_Chassis_Cal[i].Output, Motor_Course[i].Data.Velocity);
			}
			if ((Chassis_Info->trigger.Grab[1][i] == 1)){
				Chassis_Info->trigger.Chassis_Angle[i] = -90;
				PID_Calculate(&PID_Chassis_Cal[i], Chassis_Info->trigger.Chassis_Angle[i], 0);
				PID_Calculate(&PID_Chassis_Cal_V[i], PID_Chassis_Cal[i].Output, Motor_Course[i].Data.Velocity);
			}
		}
	}
}
static void Control_Measure_Update(Chassis_Info_Typedef *Chassis_Info){
	for (i = 0; i < 4; i++){
		Chassis_Info->Measure.Chassis_Velocity[i] = Motor_Advance[i].Data.Velocity;
		Chassis_Info->Measure.Chassis_Angle[i] = Motor_Course[i].Data.Angle;
		Chassis_Info->Measure.Chassis_Angle_v[i] = Motor_Course[i].Data.Velocity;
	}
	Control_Info.Measure.Gimbal_Yaw_Angle = Gimbal.Yaw_Angle;
	if(Gimbal.Yaw_Angle>=180)  Gimbal.Yaw_Angle-=360;   
  else if(Gimbal.Yaw_Angle<=-180) Gimbal.Yaw_Angle+=360;
	
	Control_Info.Measure.Gimbal_Yaw_Gyro = Gimbal.Yaw_Gyro;
	
		Chassis_Info->trigger.last_state[0] = HAL_GPIO_ReadPin(GPIOE, GPIO_PIN_13);
		Chassis_Info->trigger.last_state[1] = HAL_GPIO_ReadPin(GPIOE, GPIO_PIN_9);
		Chassis_Info->trigger.last_state[2] = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_2);
		Chassis_Info->trigger.last_state[3] = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_0);
}

static void Control_Target_Update(Chassis_Info_Typedef *Chassis_Info){
	if (Chassis_Info->trigger.Power_Up_Retain == 1)
    Control_Info.Target.Gimbal_Yaw_Angle += -REMOTO_CTRL.rc.ch[0] * 0.0005;
	else{
		 Control_Info.Target.Gimbal_Yaw_Angle =  Gimbal.Yaw_Angle;
		Chassis_Info->trigger.Power_Up_Retain = 1;
	}
	if(Control_Info.Target.Gimbal_Yaw_Angle>=180)  Control_Info.Target.Gimbal_Yaw_Angle-=360;   
  else if(Control_Info.Target.Gimbal_Yaw_Angle<=-180) Control_Info.Target.Gimbal_Yaw_Angle+=360;
if(Control_Info.Target.Gimbal_Yaw_Angle>=180)  Control_Info.Target.Gimbal_Yaw_Angle-=360;   
  else if(Control_Info.Target.Gimbal_Yaw_Angle<=-180) Control_Info.Target.Gimbal_Yaw_Angle+=360;
     
  // 计算角度偏差
Control_Info.Angle_gap = (YAW_Motor.Data.Angle - (-173.100586));
		if(Control_Info.Angle_gap>=180)  Control_Info.Angle_gap-=360;   
  else if(Control_Info.Angle_gap<=-180) Control_Info.Angle_gap+=360;
    // 拨弹盘速度（Shoot模式下）
    if (Control_Info.Control_Mode == Shoot) {
        if (REMOTO_CTRL.rc.ch[4] > 200) 
            Chassis_Info->Target.Shoot_Speed = Shoot_Info.Shoot.Shoot_DP * 540.0f;
        else 
            Chassis_Info->Target.Shoot_Speed = 0;        
    }
					
//		 Vx = REMOTO_CTRL.rc.ch[2]*5.0f; // X方向
//     Vy = REMOTO_CTRL.rc.ch[3]*5.0f; // Y方向	
//     Control_Info.Move.Vx = (-arm_sin_f32(Control_Info.Angle_gap * DegreesToRadians) * Vy + arm_cos_f32(Control_Info.Angle_gap * DegreesToRadians) * Vx);
//   	Control_Info.Move.Vy = arm_cos_f32(Control_Info.Angle_gap * DegreesToRadians) * Vy + arm_sin_f32(Control_Info.Angle_gap * DegreesToRadians) * Vx;
//		
		Vx = REMOTO_CTRL.rc.ch[3]*5.0f; // X方向
     Vy = REMOTO_CTRL.rc.ch[2]*5.0f; // Y方向				 
		Control_Info.Move.Vx = (-arm_sin_f32(Control_Info.Angle_gap * DegreesToRadians) * Vx + arm_cos_f32(Control_Info.Angle_gap * DegreesToRadians) * Vy);
	Control_Info.Move.Vy = arm_cos_f32(Control_Info.Angle_gap * DegreesToRadians) * Vx + arm_sin_f32(Control_Info.Angle_gap * DegreesToRadians) * Vy;



		// 根据控制模式计算运动指令
switch (Control_Info.Control_Mode) {
        case Shoot:
        case Follow: {  
			if(fabs(Control_Info.Angle_gap)<0.05)
			Control_Info.Move.Vw =0;
			else{
            PID_Calculate(&Follow_PID[0], 0, Control_Info.Angle_gap);
            Control_Info.Move.Vw = PID_Calculate(&Follow_PID[1], Follow_PID[0].Output, YAW_Motor.Data.Velocity) ; 
		}         
            break;
        }
        
        case Vision: {
            // 视觉模式
			if (MiniPc_Receive_Auto.Vision_Grap == 1)
            Chassis_Info->Target.Vision_Yaw_Angle = MiniPc_Receive_Auto.Vision_Yaw;
          	else Chassis_Info->Target.Vision_Yaw_Angle += -REMOTO_CTRL.rc.ch[0] * 0.0005;
	if(Chassis_Info->Target.Vision_Yaw_Angle>=180)  Chassis_Info->Target.Vision_Yaw_Angle-=360;   
  else if(Chassis_Info->Target.Vision_Yaw_Angle<=-180) Chassis_Info->Target.Vision_Yaw_Angle+=360;
			
            if ((MiniPc_Receive_Auto.Fire == 1)&& (REMOTO_CTRL.rc.ch[4]> 300)) 
                Chassis_Info->Target.Shoot_Speed = Shoot_Info.Shoot.Shoot_DP * 540.0f;
            else
                Chassis_Info->Target.Shoot_Speed = 0;
            					
            break;
        }
        				
        case Spin: {
            Control_Info.Move.Vw = 2000.0f;  
            break;
        }
				
		case Spin_Vision: {			
            // 视觉模式
		if (MiniPc_Receive_Auto.Vision_Grap == 1)
            Chassis_Info->Target.Vision_Yaw_Angle = MiniPc_Receive_Auto.Vision_Yaw;
        else Chassis_Info->Target.Vision_Yaw_Angle += -REMOTO_CTRL.rc.ch[0] * 0.0005;
	if(Chassis_Info->Target.Vision_Yaw_Angle>=180)  Chassis_Info->Target.Vision_Yaw_Angle-=360;   
  else if(Chassis_Info->Target.Vision_Yaw_Angle<=-180) Chassis_Info->Target.Vision_Yaw_Angle+=360;
            Control_Info.Move.Vw = 2000.0f;  
            if ((MiniPc_Receive_Auto.Fire == 1) && (REMOTO_CTRL.rc.ch[4]> 300)) 
                Chassis_Info->Target.Shoot_Speed = Shoot_Info.Shoot.Shoot_DP * 540.0f;
             else 
                Chassis_Info->Target.Shoot_Speed = 0;            					
            break;
        }
        case Auto:
        case Chassis_Auto: {
float _Vy;
float _Vx;					
float Area_Status = (Referee_System_Info.rfid_status.rfid_status>>23)&0x01;					
			// 自动模式
		if ((MiniPc_Receive_Auto.Fire == 1)&&(MiniPc_Receive_Auto.Vision_Grap == 1))  Chassis_Info->Target.Shoot_Speed = Shoot_Info.Shoot.Shoot_DP * 540.0f;
    else   Chassis_Info->Target.Shoot_Speed = 0;  
						
 if((Referee_System_Info.robot_status.current_HP>250)&&(MiniPc_Receive_Auto.Fire==1)&&(MiniPc_Receive_Auto.Vision_Grap==1)&&(Area_Status==1) &&(MiniPc_Receive_Auto.Fire_Switch_Spin)){
				_Vy =0;
				_Vx =0;	
			}	
else{ 
			 _Vy = -MiniPc_Receive_Auto.Vy *  2233.866;
			 _Vx = MiniPc_Receive_Auto.Vx * 2233.866;
}		  				
// float Angle_gap = INS_Info.Yaw_Angle;		
//	Control_Info.Move.Vx = (arm_cos_f32(Angle_gap * DegreesToRadians) * _Vx - arm_sin_f32(Angle_gap * DegreesToRadians) * _Vy);
//	Control_Info.Move.Vy = arm_sin_f32(Angle_gap * DegreesToRadians) * _Vx + arm_cos_f32(Angle_gap * DegreesToRadians) * _Vy;
//				

	Control_Info.Move.Vx = (-arm_sin_f32(Control_Info.Angle_gap * DegreesToRadians) * _Vx + arm_cos_f32(Control_Info.Angle_gap * DegreesToRadians) * _Vy);
	Control_Info.Move.Vy = arm_cos_f32(Control_Info.Angle_gap * DegreesToRadians) * _Vx + arm_sin_f32(Control_Info.Angle_gap * DegreesToRadians) * _Vy;

			float Auto_Vx = fabs(_Vx);
			float Auto_Vy = fabs(_Vy);
    static unsigned int Vw_Time =0;
static unsigned char is_odd_second = 0; 
			// Vw平滑处理
			static float target_vw;
			if ((Auto_Vx < 35) && (Auto_Vy < 35)) {		
    if(++Vw_Time >= 1000) {
        Vw_Time = 0;
        is_odd_second = !is_odd_second;  // 翻转
        target_vw = is_odd_second ? 5000.0f : 3000.0f;
    }
}
			
			else 	target_vw = 5000.0f; //3000.f;		
						
			Control_Info.Move.Vw = target_vw;
			if ((MiniPc_Receive_Auto.Auto_to_Vision == 1) && (MiniPc_Receive_Auto.Vision_Grap == 1))
				Chassis_Info->Target.Vision_Yaw_Angle = MiniPc_Receive_Auto.Vision_Yaw;
			else		
			    Chassis_Info->Target.Vision_Yaw_Angle = Gimbal.Yaw_Angle;			
			break;
		}
				

        case Chassis_Off:
        default: {
            // 底盘关闭或其他模式  自动进入跟随模式
           if(fabs(Control_Info.Angle_gap)<0.05)
			Control_Info.Move.Vw =0;
			else{
            PID_Calculate(&Follow_PID[0], 0, Control_Info.Angle_gap);
            Control_Info.Move.Vw = PID_Calculate(&Follow_PID[1], Follow_PID[0].Output, YAW_Motor.Data.Velocity) ; 
			}
             Control_Info.Shoot_Output = 0;
            break;
			
        }
    }
	// 舵向轮解算  
	Chassis_Info->Target.Chassis_Angle[0] = -(atan2f((Control_Info.Move.Vx + Control_Info.Move.Vw * sin45 * R), (Control_Info.Move.Vy + Control_Info.Move.Vw * sin45 * R)) * RadiansToDegrees);
	Chassis_Info->Target.Chassis_Angle[1] = -(atan2f((Control_Info.Move.Vx + Control_Info.Move.Vw * sin45 * R), (Control_Info.Move.Vy - Control_Info.Move.Vw * sin45 * R)) * RadiansToDegrees);
	Chassis_Info->Target.Chassis_Angle[2] = -(atan2f((Control_Info.Move.Vx - Control_Info.Move.Vw * sin45 * R), (Control_Info.Move.Vy + Control_Info.Move.Vw * sin45 * R)) * RadiansToDegrees);
	Chassis_Info->Target.Chassis_Angle[3] = -(atan2f((Control_Info.Move.Vx - Control_Info.Move.Vw * sin45 * R), (Control_Info.Move.Vy - Control_Info.Move.Vw * sin45 * R)) * RadiansToDegrees);
		
	Chassis_Info->Measure.Absolute_Angle[0] = (Chassis_Info->trigger.Chassis_Angle_average[2][0] - Motor_Course[0].Data.Angle + Chassis_Info->Target.Chassis_Angle[0]);
	Chassis_Info->Measure.Absolute_Angle[1] = (Chassis_Info->trigger.Chassis_Angle_average[2][1] - Motor_Course[1].Data.Angle + Chassis_Info->Target.Chassis_Angle[1]);
	Chassis_Info->Measure.Absolute_Angle[2] = (Chassis_Info->trigger.Chassis_Angle_average[2][2] - Motor_Course[2].Data.Angle + Chassis_Info->Target.Chassis_Angle[2]);
	Chassis_Info->Measure.Absolute_Angle[3] = (Chassis_Info->trigger.Chassis_Angle_average[2][3] - Motor_Course[3].Data.Angle + Chassis_Info->Target.Chassis_Angle[3]);

	for (i = 0; i < 4; i++){
		// 限制舵向角度在+-180之间
	if(Chassis_Info->Measure.Absolute_Angle[i]>=180)  Chassis_Info->Measure.Absolute_Angle[i]-=360;   
  else if(Chassis_Info->Measure.Absolute_Angle[i]<=-180) Chassis_Info->Measure.Absolute_Angle[i]+=360;
		
		if (fabsf(Chassis_Info->Measure.Absolute_Angle[i]) < 90.f)
			Chassis_Info->trigger.K[i] = 1.0f;
		//优劣弧判断
		else if (fabsf(Chassis_Info->Measure.Absolute_Angle[i]) >= 90.f){
			if (Chassis_Info->Measure.Absolute_Angle[i] >= 90){
				Chassis_Info->Measure.Absolute_Angle[i] -= 180.0f;
				Chassis_Info->trigger.K[i] = -1.0f;
			}
			else 
				 if (Chassis_Info->Measure.Absolute_Angle[i] <= -90){
				Chassis_Info->Measure.Absolute_Angle[i] += 180.0f;
				Chassis_Info->trigger.K[i] = -1.0f;
			}
		}
	}
	// 行进轮解算
	Chassis_Info->Target.Chassis_Velocity[0] = -Chassis_Info->trigger.K[0]* (Q_sqrt(powf(Control_Info.Move.Vx + Control_Info.Move.Vw * sin45, 2.f) + powf(Control_Info.Move.Vy + Control_Info.Move.Vw * sin45, 2.f)));
	Chassis_Info->Target.Chassis_Velocity[1] = -Chassis_Info->trigger.K[1]* (Q_sqrt(powf(Control_Info.Move.Vx - Control_Info.Move.Vw * sin45, 2.f) + powf(Control_Info.Move.Vy - Control_Info.Move.Vw * sin45, 2.f)));
	Chassis_Info->Target.Chassis_Velocity[2] = Chassis_Info->trigger.K[2] * (Q_sqrt(powf(Control_Info.Move.Vx - Control_Info.Move.Vw * sin45, 2.f) + powf(Control_Info.Move.Vy + Control_Info.Move.Vw * sin45, 2.f)));
	Chassis_Info->Target.Chassis_Velocity[3] = Chassis_Info->trigger.K[3] * (Q_sqrt(powf(Control_Info.Move.Vx + Control_Info.Move.Vw * sin45, 2.f) + powf(Control_Info.Move.Vy - Control_Info.Move.Vw * sin45, 2.f)));
}

//卡弹反转
void Stop_Detection(){
	
	  if ((Shoot_Motor.Data.Current >= 9800) && (!Shoot_Info.Shoot.Shoot_Grap)) {
            Shoot_Info.Shoot.Stuck_Times++;
            if (Shoot_Info.Shoot.Stuck_Times > 150){  
                Shoot_Info.Shoot.Shoot_Grap  = 1;
                Shoot_Info.Shoot.Stuck_Times= 0;
            }
        }
		
	 shooter_17mm_1_barrel_heat = Referee_System_Info.power_heat_data.shooter_17mm_1_barrel_heat;
	 if((Shoot_Motor.Data.Velocity > 8000) && (Referee_System_Info.power_heat_data.shooter_17mm_1_barrel_heat == shooter_17mm_1_barrel_heat)&&(Referee_System_Info.game_status.game_progress ==4)){
		          Shoot_Info.Shoot.Stuck_Times++;
            if (Shoot_Info.Shoot.Stuck_Times > 100){  
                Shoot_Info.Shoot.Shoot_Grap  = 1;
                Shoot_Info.Shoot.Stuck_Times= 0;
						}
	}

	
		// 卡弹检测
    if (Shoot_Info.Shoot.Shoot_Grap  == 1){
            Shoot_Info.Shoot.Return_Time++;		
					Shoot_Info.Shoot.Output = PID_Calculate(&PID_Shoot_Back,-5400, Shoot_Motor.Data.Velocity);
					if(Shoot_Info.Shoot.Return_Time >= 100){
            if ((Shoot_Motor.Data.Current < 6000) || (Shoot_Info.Shoot.Return_Time >= 150)||(Referee_System_Info.power_heat_data.shooter_17mm_1_barrel_heat != shooter_17mm_1_barrel_heat)){						
                Shoot_Info.Shoot.Return_Time = 0;
                Shoot_Info.Shoot.Shoot_Grap  = 0;
            }
        } 
			}
else Shoot_Info.Shoot.Output = PID_Calculate(&PID_Shoot,Chassis_Info.Target.Shoot_Speed, Shoot_Motor.Data.Velocity);				
	
}

//超电
void Control_SuperCap_Mode_Update(Control_Info_Typedef *Control_Info)        //当开启超电时底盘功率上限设置
{
			if(Chassis_Info.Supercap.Persent >= 15){
		Chassis_Info.Supercap.Power_Max  =Referee_System_Info.robot_status.chassis_power_limit-PID_Buffer.Output+100;
				Chassis_Info.Supercap.Mode_State=1;
		 }
			else{
					Chassis_Info.Supercap.Power_Max = Referee_System_Info.robot_status.chassis_power_limit-PID_Buffer.Output;
				Chassis_Info.Supercap.Mode_State=1;
			}
			
			Chassis_Info.Power_Max= Chassis_Info.Supercap.Power_Max;
}

//热量控制
static void Fire_Ctrl(){
//剩余热量
	Shoot_Info.HeatCtrl.SYS_Qres = Referee_System_Info.robot_status.shooter_barrel_heat_limit - Referee_System_Info.power_heat_data.shooter_17mm_1_barrel_heat;
	
//	if( Shoot_Info.HeatCtrl.Last_SYS_Qrse != Shoot_Info.HeatCtrl.SYS_Qres){	 //虚拟枪口
//Shoot_Info.HeatCtrl.SYS_Qres = Referee_System_Info.robot_status.shooter_barrel_heat_limit - Referee_System_Info.power_heat_data.shooter_17mm_1_barrel_heat ;
//	}
//	else{
//				Shoot_Info.HeatCtrl.SYS_Qres =Shoot_Info.HeatCtrl.Qres;
//	}
//		
if(Shoot_Info.HeatCtrl.SYS_Qres > 100){
	Shoot_Info.Shoot.Shoot_DP = 18.0f;  //正常拨弹盘速度	
	}
else if((Shoot_Info.HeatCtrl.SYS_Qres > 20) &&((Shoot_Info.HeatCtrl.SYS_Qres <100))){ 
float a = (float)(Referee_System_Info.robot_status.shooter_barrel_cooling_value);
float m = (float)Shoot_Info.HeatCtrl.SYS_Qres;
float d = Shoot_Info.HeatCtrl.BulletHeat17;
	   if (Shoot_Info.HeatCtrl.ShootCount == 0){
     Shoot_Info.HeatCtrl.ShootTime = (m + 2 * a) * 10;  //正常射击时间
        VAL_LIMIT(Shoot_Info.HeatCtrl.ShootTime, 100, 5600);
        if (m < 50){
         Shoot_Info.HeatCtrl.Shoot_Speed = (d * m - a - 3 * d) / (d * (Shoot_Info.HeatCtrl.ShootTime / 100.0f)) + a / d;
        }
        else{
         Shoot_Info.HeatCtrl.Shoot_Speed = (d * m - a - 7 * d) / (d * (Shoot_Info.HeatCtrl.ShootTime / 100.0f)) + a / d;
        }
    }
    else if (0 < Shoot_Info.HeatCtrl.ShootCount && Shoot_Info.HeatCtrl.ShootCount < Shoot_Info.HeatCtrl.ShootTime){
     Shoot_Info.Shoot.Shoot_DP = Shoot_Info.HeatCtrl.Shoot_Speed ;
        VAL_LIMIT(Shoot_Info.Shoot.Shoot_DP, 0.0f, 20.0f);
    }
    else{
        Shoot_Info.Shoot.Shoot_DP = (a / d);
        if (Shoot_Info.Shoot.Shoot_DP < 1.f)
            Shoot_Info.Shoot.Shoot_DP = 0;
        VAL_LIMIT(Shoot_Info.Shoot.Shoot_DP, 0.0f, 20.0f);
    }
    if (Shoot_Info.HeatCtrl.ShootCount < Shoot_Info.HeatCtrl.ShootTime){
        Shoot_Info.HeatCtrl.ShootCount++;
    }
    Shoot_Info.HeatCtrl.Last_Shoot_time = Shoot_Info.HeatCtrl.ShootTime;
    if (m>= 40){
        if (Shoot_Info.HeatCtrl.ShootCount >= Shoot_Info.HeatCtrl.ShootTime){
            Shoot_Info.HeatCtrl.ShootCount = 0;
        }
    }
    else if (m<= 25){
        Shoot_Info.HeatCtrl.ShootCount = Shoot_Info.HeatCtrl.Last_Shoot_time;
    }

}
else if (Shoot_Info.HeatCtrl.SYS_Qres <= 25){
	Shoot_Info.Shoot.Shoot_DP = 0.0f;  //停止拨弹盘
}
Shoot_Info.HeatCtrl.Last_SYS_Qrse  = Shoot_Info.HeatCtrl.SYS_Qres;
}


static void Control(Chassis_Info_Typedef *Chassis_Info){
	Control_Info.Gimbal_Yaw_Err = Control_Info.Target.Gimbal_Yaw_Angle -Control_Info.Measure.Gimbal_Yaw_Angle;
	if(Control_Info.Gimbal_Yaw_Err>=180)  Control_Info.Gimbal_Yaw_Err-=360;   
  else if(Control_Info.Gimbal_Yaw_Err<=-180) Control_Info.Gimbal_Yaw_Err+=360;	
	PID_Calculate(&PID_Yaw_KeyBoard[0], 0, Control_Info.Gimbal_Yaw_Err);
	PID_Calculate(&PID_Yaw_KeyBoard[1], PID_Yaw_KeyBoard[0].Output, Control_Info.Measure.Gimbal_Yaw_Gyro);
	
	// 自瞄	
	 Control_Info.Vision.Last_Yaw_PID_Output=PID_Yaw_Vision[0].Output;
	
	Control_Info.Vision_Yaw_Err = Chassis_Info->Target.Vision_Yaw_Angle - Control_Info.Measure.Gimbal_Yaw_Angle;
  if(Control_Info.Vision_Yaw_Err>=180)  Control_Info.Vision_Yaw_Err-=360;   
  else if(Control_Info.Vision_Yaw_Err<=-180) Control_Info.Vision_Yaw_Err+=360;
	
	
	aba =( PID_Yaw_Vision[0].Output - Control_Info.Vision.Last_Yaw_PID_Output) * 1.4;
	PID_Calculate(&PID_Yaw_Vision[0], 0, Control_Info.Vision_Yaw_Err);
	PID_Calculate(&PID_Yaw_Vision[1], PID_Yaw_Vision[0].Output-aba, Control_Info.Measure.Gimbal_Yaw_Gyro);

    PID_Calculate(&PID_Auto, 150.0f, Gimbal.Yaw_Gyro); // yaw轴pid计算
	PID_Calculate(&PID_Buffer,60,Referee_System_Info.power_heat_data.buffer_energy);
	
	for (int i = 0; i < 4; i++){
		PID_Calculate(&PID_Chassis_velocity[i], Chassis_Info->Target.Chassis_Velocity[i], Chassis_Info->Measure.Chassis_Velocity[i]);
		PID_Calculate(&PID_Chassis_angle[i], Chassis_Info->Measure.Absolute_Angle[i], 0);
		PID_Calculate(&PID_Chassis_angle_v[i], PID_Chassis_angle[i].Output, Chassis_Info->Measure.Chassis_Angle_v[i]);
	}
}

static void Control_Info_Update(Chassis_Info_Typedef *Chassis_Info) {
	 if (Control_Info.Control_Mode == Off){
		for (int i = 0; i < 4; i++){
			Chassis_Info->Output.Chassis_Velocity[i] = 0;
			Chassis_Info->Output.Chassis_Angel[i] = 0;
			Control_Info.Yaw_Output = 0;
			Control_Info.Shoot_Output = 0.0f;
			Chassis_Info->trigger.Power_Up_Retain = 0;
		}
		return;
	}
	else if (Chassis_Info->trigger.need_trigger == 1) {
        //校准模式 
        Control_Info.Yaw_Output = 0;
        Control_Info.Shoot_Output = 0.0f;
      
        for (int i = 0; i < 4; i++) {
            Chassis_Info->Output.Chassis_Velocity[i] = 0;
            Chassis_Info->Output.Chassis_Angel[i] = PID_Chassis_Cal_V[i].Output;
        }
        return;  // 直接返回
    }
    else if (Chassis_Info->trigger.need_trigger == 2) {
   //校准完成
  //正常云台控制
    switch (Control_Info.Control_Mode) {
        case Vision:
            Control_Info.Yaw_Output = PID_Yaw_Vision[1].Output;
            Control_Info.Shoot_Output = Shoot_Info.Shoot.Output;
            break;
				
		case Spin_Vision:
            Control_Info.Yaw_Output = PID_Yaw_Vision[1].Output;
            Control_Info.Shoot_Output = Shoot_Info.Shoot.Output;
            break;
            
        case Auto:
		if((MiniPc_Receive_Auto.Auto_to_Vision == 1)&&(MiniPc_Receive_Auto.Vision_Grap == 1)){
            Control_Info.Yaw_Output = PID_Yaw_Vision[1].Output;
				 if(Referee_System_Info.game_status.game_progress ==4 )
            Control_Info.Shoot_Output = Shoot_Info.Shoot.Output;
				 else Control_Info.Shoot_Output = 0;
			 }					 
       else {
		   Control_Info.Yaw_Output = PID_Auto.Output;          
            Control_Info.Shoot_Output = 0;
			 }
            break;
            
        case Chassis_Auto:
		   Control_Info.Yaw_Output = PID_Auto.Output;   
            Control_Info.Shoot_Output = 0;
            break;
            
        case Shoot:
            Control_Info.Yaw_Output = PID_Yaw_KeyBoard[1].Output;
            Control_Info.Shoot_Output = Shoot_Info.Shoot.Output;
            break;
            
        case Follow:
            Control_Info.Yaw_Output = PID_Yaw_KeyBoard[1].Output;  // 或其他跟随控制
            Control_Info.Shoot_Output = 0;
            break;
            
        case Spin:
            Control_Info.Yaw_Output =  PID_Yaw_KeyBoard[1].Output;  
            Control_Info.Shoot_Output = 0;
            break;
            
        case Chassis_Off:
            Control_Info.Yaw_Output = PID_Yaw_KeyBoard[1].Output;  // 云台可用
            Control_Info.Shoot_Output = 0;
            break;
            
        default:  // 其他模式默认失能
            Control_Info.Yaw_Output = 0;
            Control_Info.Shoot_Output = 0;
            break;
    }
      //底盘控制
for (int i = 0; i < 4; i++) {
    switch (Control_Info.Control_Mode) {
        case Vision:
            Chassis_Info->Output.Chassis_Velocity[i] = PID_Chassis_velocity[i].Output;
            Chassis_Info->Output.Chassis_Angel[i] = PID_Chassis_angle_v[i].Output;
            break;
				
		case Spin_Vision:
            Chassis_Info->Output.Chassis_Velocity[i] = PID_Chassis_velocity[i].Output;
            Chassis_Info->Output.Chassis_Angel[i] = PID_Chassis_angle_v[i].Output;
            break;
            
        case Auto:
	      if(Referee_System_Info.game_status.game_progress ==4 ){
			Chassis_Info->Output.Chassis_Velocity[i] =PID_Chassis_velocity[i].Output;
            Chassis_Info->Output.Chassis_Angel[i] = PID_Chassis_angle_v[i].Output;
          }
			else{
			Chassis_Info->Output.Chassis_Velocity[i] = 0;
            Chassis_Info->Output.Chassis_Angel[i] = 0;
			}
            break;
            
        case Chassis_Auto:
			Chassis_Info->Output.Chassis_Velocity[i] =PID_Chassis_velocity[i].Output;
            Chassis_Info->Output.Chassis_Angel[i] = PID_Chassis_angle_v[i].Output;
            break;
            
        case Shoot:
            Chassis_Info->Output.Chassis_Velocity[i] = PID_Chassis_velocity[i].Output;
            Chassis_Info->Output.Chassis_Angel[i] = PID_Chassis_angle_v[i].Output;
            break;
            
        case Follow:
            Chassis_Info->Output.Chassis_Velocity[i] = PID_Chassis_velocity[i].Output;
            Chassis_Info->Output.Chassis_Angel[i] = PID_Chassis_angle_v[i].Output;
            break;
            
        case Spin:
            Chassis_Info->Output.Chassis_Velocity[i] = PID_Chassis_velocity[i].Output;
            Chassis_Info->Output.Chassis_Angel[i] = PID_Chassis_angle_v[i].Output;
            break;
            
        case Chassis_Off:
            Chassis_Info->Output.Chassis_Velocity[i] = 0;
            Chassis_Info->Output.Chassis_Angel[i] = 0;
            break;
            
        default:  // 其他模式默认失能
            Chassis_Info->Output.Chassis_Velocity[i] = 0;
            Chassis_Info->Output.Chassis_Angel[i] = 0;
            break;
     }

     }  
  }
}

//
static void Revival_Calibration(void){ 
	if ((Referee_System_Info.robot_status.mains_power_chassis_output == 0)||(Referee_System_Info.robot_status.current_HP==0))
	Control_Info.Symbol.Revival_Calibration_Grap = 1;
	else 	Control_Info.Symbol.Revival_Calibration_Grap = 0;
	 if (Control_Info.Control_Mode == Off){
		    Chassis_Info.trigger.need_trigger = 1;
      for (int i = 0; i < 4; i++) {
				Chassis_Info.trigger.Grab[0][i] = 0;
				Chassis_Info.trigger.Grab[1][i] = 0;
				Chassis_Info.trigger.Calibrate_State[i] = 0;
				Chassis_Info.trigger.Chassis_Angle[i] = 0.0f;
	 }
				Chassis_Info.Power_Max=100;
 }
		 
else if(Control_Info.Symbol.Revival_Calibration_Grap == 1 ){ //失能重新初始化
  Chassis_Info.trigger.need_trigger = 1;	
      for (int i = 0; i < 4; i++) {
				Chassis_Info.trigger.Grab[0][i] = 0;
				Chassis_Info.trigger.Grab[1][i] = 0;
				Chassis_Info.trigger.Calibrate_State[i] = 0;
				Chassis_Info.trigger.Chassis_Angle[i] = 0.0f;
            }
				Chassis_Info.Power_Max= 100;
	Control_Info.Symbol.Revival_Calibration_Grap = 0;			
    }

	}

///////功率控制
void Power_Ctrl()
{	
	int FL = 2, FB = 3, RB = 1, RL = 0;
	for ( i = 0; i < 4; i++){	
		LowPassFilter1p_Update(&LPF_Motor[i],Motor_Course[i].Data.Current);
		PowerCtrl_Info[0].Target.Omiga[i] = (Motor_Course[i].Data.Velocity/9.55);
		PowerCtrl_Info[0].Target.Torque[i] = ((LPF_Motor[i].Output) * 4.577e-5);
		PowerCtrl_Info[0].Target.Omiga_2[i] = powf(PowerCtrl_Info[0].Target.Omiga[i], 2.f);
		PowerCtrl_Info[0].Target.Torque_2[i] = powf(PowerCtrl_Info[0].Target.Torque[i], 2.f);
		PowerCtrl_Info[0].Target.Power_In[i] = (PowerCtrl_Info[0].K1 * PowerCtrl_Info[0].Target.Torque_2[i] + PowerCtrl_Info[0].K2 * PowerCtrl_Info[0].Target.Omiga_2[i] + PowerCtrl_Info[0].Target.Omiga[i]  * PowerCtrl_Info[0].Target.Torque[i]);

		PowerCtrl_Info[1].Target.Omiga[i] = (Motor_Advance[i].Data.Velocity/9.55);
		PowerCtrl_Info[1].Target.Torque[i] = ((Motor_Advance[i].Data.Current) * 4.577e-5);
		PowerCtrl_Info[1].Target.Omiga_2[i] = powf(PowerCtrl_Info[1].Target.Omiga[i], 2.f);
		PowerCtrl_Info[1].Target.Torque_2[i] = powf(PowerCtrl_Info[1].Target.Torque[i], 2.f);
		PowerCtrl_Info[1].Target.Power_In[i] = (PowerCtrl_Info[1].K1 * PowerCtrl_Info[1].Target.Torque_2[i] + PowerCtrl_Info[1].K2 * PowerCtrl_Info[1].Target.Omiga_2[i] + PowerCtrl_Info[1].Target.Omiga[i]  * PowerCtrl_Info[1].Target.Torque[i]);
	}

	PowerCtrl_Info[0].Sum.Torque2_Sum = PowerCtrl_Info[0].Target.Torque_2[0] + PowerCtrl_Info[0].Target.Torque_2[1] + PowerCtrl_Info[0].Target.Torque_2[2] + PowerCtrl_Info[0].Target.Torque_2[3];
	PowerCtrl_Info[0].Sum.Omiga2_Sum = PowerCtrl_Info[0].Target.Omiga_2[0] + PowerCtrl_Info[0].Target.Omiga_2[1] + PowerCtrl_Info[0].Target.Omiga_2[2] + PowerCtrl_Info[0].Target.Omiga_2[3];
	PowerCtrl_Info[0].Sum.Power_Sum = PowerCtrl_Info[0].Target.Power_In[0] + PowerCtrl_Info[0].Target.Power_In[1] + PowerCtrl_Info[0].Target.Power_In[2] + PowerCtrl_Info[0].Target.Power_In[3] + PowerCtrl_Info[0].K3;
	PowerCtrl_Info[0].Power_Allin = PowerCtrl_Info[0].Sum.Power_Sum;
	PowerCtrl_Info[0].Power_Max = 0.8 * (Chassis_Info.Power_Max);
	VAL_LIMIT(PowerCtrl_Info[0].Power_Allin, -PowerCtrl_Info[0].Power_Max, PowerCtrl_Info[0].Power_Max);

	PowerCtrl_Info[1].Sum.Torque2_Sum = PowerCtrl_Info[1].Target.Torque_2[0] + PowerCtrl_Info[1].Target.Torque_2[1] + PowerCtrl_Info[1].Target.Torque_2[2] + PowerCtrl_Info[1].Target.Torque_2[3];
	PowerCtrl_Info[1].Sum.Omiga2_Sum = PowerCtrl_Info[1].Target.Omiga_2[0] + PowerCtrl_Info[1].Target.Omiga_2[1] + PowerCtrl_Info[1].Target.Omiga_2[2] + PowerCtrl_Info[1].Target.Omiga_2[3];
	PowerCtrl_Info[1].Sum.Power_Sum = PowerCtrl_Info[1].Target.Power_In[0] + PowerCtrl_Info[1].Target.Power_In[1] + PowerCtrl_Info[1].Target.Power_In[2] + PowerCtrl_Info[1].Target.Power_In[3] + PowerCtrl_Info[1].K3;
	PowerCtrl_Info[1].Power_Allin = PowerCtrl_Info[1].Sum.Power_Sum;
	PowerCtrl_Info[1].Power_Max = Chassis_Info.Power_Max - fabs(PowerCtrl_Info[0].Power_Allin); // f_Ramp_Calc(PowerCtrl_Info[1].Power_Max,Chassis_Info.Power_Max - fabs(PowerCtrl_Info[0].Power_Allin),1);

	VAL_LIMIT(PowerCtrl_Info[1].Power_Allin, -PowerCtrl_Info[1].Power_Max, PowerCtrl_Info[1].Power_Max);
	LowPassFilter1p_Update(&LPF_ChassisPower,Chassis_Info.Supercap.Chassis_Power);
	RLS_Power_Info.Data.U[0] = PowerCtrl_Info[0].Power_Allin + PowerCtrl_Info[1].Power_Allin;
	RLS_Power_Info.Data.Y[0] =LPF_ChassisPower.Output;
	RLS_Power_Info.Data.X[0] = PowerCtrl_Info[0].Sum.Torque2_Sum;
	RLS_Power_Info.Data.X[1] = PowerCtrl_Info[0].Sum.Omiga2_Sum;
	RLS_Power_Info.Data.X[2] = PowerCtrl_Info[1].Sum.Torque2_Sum;
	RLS_Power_Info.Data.X[3] = PowerCtrl_Info[1].Sum.Omiga2_Sum;

//	RLS_Update(&RLS_Power_Info);
	PowerCtrl_Info[0].K1 = RLS_Power_Info.Data.W[0];
	PowerCtrl_Info[0].K2 = RLS_Power_Info.Data.W[1];
	PowerCtrl_Info[1].K1 = RLS_Power_Info.Data.W[2];
	PowerCtrl_Info[1].K2 = RLS_Power_Info.Data.W[3];

	PowerCtrl_Info[0].Sum.Err_Sum = fabsf(PID_Chassis_angle_v[FL].Err[0]) + fabsf(PID_Chassis_angle_v[FB].Err[0]) + fabsf(PID_Chassis_angle_v[RB].Err[0]) + fabsf(PID_Chassis_angle_v[RL].Err[0]);
	PowerCtrl_Info[1].Sum.Err_Sum = fabsf(PID_Chassis_velocity[FL].Err[0]) + fabsf(PID_Chassis_velocity[FB].Err[0]) + fabsf(PID_Chassis_velocity[RB].Err[0]) + fabsf(PID_Chassis_velocity[RL].Err[0]);

	for (int i = 0; i < 4; i++)
		PowerCtrl_Info[0].Err[i] = PID_Chassis_angle_v[i].Err[0];
	// 输入PID误差
	PowerCtrl_Info[0].Sum.Err_Sum = fabsf(PowerCtrl_Info[0].Err[FL]) + fabsf(PowerCtrl_Info[0].Err[FB]) + fabsf(PowerCtrl_Info[0].Err[RB]) + fabsf(PowerCtrl_Info[0].Err[RL]);
	// 计算PID误差和
	if (PowerCtrl_Info[0].Sum.Err_Sum > PowerCtrl_Info[0].Err_Upper)
		PowerCtrl_Info[0].K = 1;
	else if (PowerCtrl_Info[0].Sum.Err_Sum < PowerCtrl_Info[0].Err_Lower)
		PowerCtrl_Info[0].K = 0;
	else
		PowerCtrl_Info[0].K = (PowerCtrl_Info[0].Sum.Err_Sum - PowerCtrl_Info[0].Err_Lower) / (PowerCtrl_Info[0].Err_Upper - PowerCtrl_Info[0].Err_Lower);

	for (int i = 0; i < 4; i++)
		PowerCtrl_Info[1].Err[i] = PID_Chassis_velocity[i].Err[0];
	// 输入PID误差
	PowerCtrl_Info[1].Sum.Err_Sum = fabsf(PowerCtrl_Info[1].Err[FL]) + fabsf(PowerCtrl_Info[1].Err[FB]) + fabsf(PowerCtrl_Info[1].Err[RB]) + fabsf(PowerCtrl_Info[1].Err[RL]);
	// 计算PID误差和
	if (PowerCtrl_Info[1].Sum.Err_Sum > PowerCtrl_Info[1].Err_Upper)
		PowerCtrl_Info[1].K = 1;
	else if (PowerCtrl_Info[0].Sum.Err_Sum < PowerCtrl_Info[1].Err_Lower)
		PowerCtrl_Info[1].K = 0;
	else
		PowerCtrl_Info[1].K = (PowerCtrl_Info[1].Sum.Err_Sum - PowerCtrl_Info[1].Err_Lower) / (PowerCtrl_Info[1].Err_Upper - PowerCtrl_Info[1].Err_Lower);
	// 计算分配因子K

	for (int i = 0; i < 4; i++){
		PowerCtrl_Info[0].Menbership[i] = (PowerCtrl_Info[0].K * (fabs(PowerCtrl_Info[0].Err[i]) / PowerCtrl_Info[0].Sum.Err_Sum) + (1 - PowerCtrl_Info[0].K) * (fabs(PowerCtrl_Info[0].Target.Power_In[i]) / PowerCtrl_Info[0].Sum.Power_Sum));
		VAL_LIMIT(PowerCtrl_Info[0].Menbership[i], 0, 1);
		PowerCtrl_Info[1].Menbership[i] = (PowerCtrl_Info[1].K * (fabs(PowerCtrl_Info[1].Err[i]) / PowerCtrl_Info[1].Sum.Err_Sum) + (1 - PowerCtrl_Info[1].K) * (fabs(PowerCtrl_Info[1].Target.Power_In[i]) / PowerCtrl_Info[1].Sum.Power_Sum));
		VAL_LIMIT(PowerCtrl_Info[1].Menbership[i], 0, 1);
		PowerCtrl_Info[0].Power_Limit[i] = PowerCtrl_Info[0].Menbership[i] * PowerCtrl_Info[0].Power_Max; // 港科大P分配
		PowerCtrl_Info[1].Power_Limit[i] = PowerCtrl_Info[1].Menbership[i] * PowerCtrl_Info[1].Power_Max; // 港科大P分配
	}

	if (PowerCtrl_Info[0].Sum.Power_Sum >= PowerCtrl_Info[0].Power_Max){
		for (int i = 0; i < 4; i++){
			PowerCtrl_Info[0].A = PowerCtrl_Info[0].K1;
			PowerCtrl_Info[0].B = PowerCtrl_Info[0].Target.Omiga[i];
			PowerCtrl_Info[0].C = PowerCtrl_Info[0].Target.Omiga_2[i] * PowerCtrl_Info[0].K2 + PowerCtrl_Info[0].K3 - PowerCtrl_Info[0].Power_Limit[i];
			PowerCtrl_Info[0].Delta = powf(PowerCtrl_Info[0].B, 2.f) - 4 * PowerCtrl_Info[0].A * PowerCtrl_Info[0].C;
			if (isnan(PowerCtrl_Info[0].Delta) == 1 || isinf(PowerCtrl_Info[0].Delta) == 1 || (PowerCtrl_Info[0].Delta) < 0)
				PowerCtrl_Info[0].Delta = 0;
			if (PowerCtrl_Info[0].Delta >= 0){
				PowerCtrl_Info[0].Sqrt = sqrt(PowerCtrl_Info[0].Delta);

				if (Chassis_Info.Output.Chassis_Angel[i] >= 0){
					PowerCtrl_Info[0].Torque[i] = (-PowerCtrl_Info[0].B + PowerCtrl_Info[0].Sqrt) / (2 * PowerCtrl_Info[0].A);
					Chassis_Info.Output.Chassis_Angel[i] = (PowerCtrl_Info[0].Torque[i] / 4.577e-5);
				}
				else{
					PowerCtrl_Info[0].Torque[i] = (-PowerCtrl_Info[0].B + PowerCtrl_Info[0].Sqrt) / (2 * PowerCtrl_Info[0].A);
					Chassis_Info.Output.Chassis_Angel[i] = (PowerCtrl_Info[0].Torque[i] / 4.577e-5);
				}
			}
			else{
				if (Chassis_Info.Output.Chassis_Angel[i] >= 0){
					PowerCtrl_Info[0].Torque[i] = (-PowerCtrl_Info[0].B) / (2 * PowerCtrl_Info[0].A);
					Chassis_Info.Output.Chassis_Angel[i] = (PowerCtrl_Info[0].Torque[i] / 4.577e-5);
				}
				else{
					PowerCtrl_Info[0].Torque[i] = (-PowerCtrl_Info[0].B) / (2 * PowerCtrl_Info[0].A);
					Chassis_Info.Output.Chassis_Angel[i] =(PowerCtrl_Info[0].Torque[i] / 4.577e-5);
				}
			}
		}
	}
	else{
		for (int i = 0; i < 4; i++)
			Chassis_Info.Output.Chassis_Angel[i] = PID_Chassis_angle_v[i].Output;
	}

		if (PowerCtrl_Info[1].Sum.Power_Sum >= PowerCtrl_Info[1].Power_Max){
			for (i = 0; i < 4; i++){
				PowerCtrl_Info[1].A = PowerCtrl_Info[1].K1;
				PowerCtrl_Info[1].B = PowerCtrl_Info[1].Target.Omiga[i];
				PowerCtrl_Info[1].C = PowerCtrl_Info[1].Target.Omiga_2[i] * PowerCtrl_Info[1].K2 + PowerCtrl_Info[1].K3 - PowerCtrl_Info[1].Power_Limit[i];
				PowerCtrl_Info[1].Delta = powf(PowerCtrl_Info[1].B, 2.f) - 4 * PowerCtrl_Info[1].A * PowerCtrl_Info[1].C;

				if (isnan(PowerCtrl_Info[1].Delta) == 1 || isinf(PowerCtrl_Info[1].Delta) == 1 || (PowerCtrl_Info[1].Delta) < 0)
					PowerCtrl_Info[1].Delta = 0;
				if (PowerCtrl_Info[1].Delta >= 0)
				{
					PowerCtrl_Info[1].Sqrt = sqrt(PowerCtrl_Info[1].Delta);
					if (Chassis_Info.Output.Chassis_Velocity[i] >= 0)
					{
						PowerCtrl_Info[1].Torque[i] = (-PowerCtrl_Info[1].B + PowerCtrl_Info[1].Sqrt) / (2 * PowerCtrl_Info[1].A);
						Chassis_Info.Output.Chassis_Velocity[i] = (PowerCtrl_Info[1].Torque[i] / 4.577e-5);//
					}
					else
					{
						PowerCtrl_Info[1].Torque[i] = (-PowerCtrl_Info[1].B - PowerCtrl_Info[1].Sqrt) / (2 * PowerCtrl_Info[1].A);
						Chassis_Info.Output.Chassis_Velocity[i] =(PowerCtrl_Info[1].Torque[i] / 4.577e-5);//PowerCtrl_Info[1].Torque[i];
					}
				}
				else
				{
					if (Chassis_Info.Output.Chassis_Velocity[i] >= 0)
					{
						PowerCtrl_Info[1].Torque[i] = (-PowerCtrl_Info[1].B) / (2 * PowerCtrl_Info[1].A);
						Chassis_Info.Output.Chassis_Velocity[i] =(PowerCtrl_Info[1].Torque[i] / 4.577e-5);// 
					}
					else
					{
						PowerCtrl_Info[1].Torque[i] = (-PowerCtrl_Info[1].B) / (2 * PowerCtrl_Info[1].A);
						Chassis_Info.Output.Chassis_Velocity[i] =(PowerCtrl_Info[1].Torque[i] / 4.577e-5);
					}
				}
			}
		}
		else
			for (int i = 0; i < 4; i++)
			{
				Chassis_Info.Output.Chassis_Velocity[i] = PID_Chassis_velocity[i].Output;
			}

}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    /* Prevent unused argument(s) compilation warning */
    UNUSED(GPIO_Pin);
    if (GPIO_Pin == GPIO_PIN_13)
      	Chassis_Info.trigger.now_state[0] = HAL_GPIO_ReadPin(GPIOE, GPIO_PIN_13); // 13  
    if (GPIO_Pin == GPIO_PIN_9)
        Chassis_Info.trigger.now_state[1] = HAL_GPIO_ReadPin(GPIOE, GPIO_PIN_9);  // 9
    if (GPIO_Pin == GPIO_PIN_2)
        Chassis_Info.trigger.now_state[2] = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_2);  // 0
    if (GPIO_Pin == GPIO_PIN_0)
       	Chassis_Info.trigger.now_state[3] = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_0);  // 2

    /* NOTE: This function Should not be modified, when the callback is needed,
             the HAL_GPIO_EXTI_Callback could be implemented in the user file
     */
}