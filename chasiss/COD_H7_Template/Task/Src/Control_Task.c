#include "Control_Task.h"
#include "bsp_can.h"
#include "cmsis_os.h"
#include "Motor.h"
#include "pid.h"
#include "usart.h"
#include "remote_control.h"
#include "math.h"
#include "arm_math.h"
#include "Bmi088.h"
#include "Quaternion.h"
#include "bsp_uart.h"
#include "INS_Task.h"
#include "lpf.h"
#include "bsp_rs485.h"
#include "fdcan.h"
#include "RLS.h"
#include "Config.h"
#include "bsp_uart.h"
#include "stdio.h"
#include "bsp_uart.h"
#include "Config.h"
#include "main.h"
#include "tim.h"
#include "gpio.h"
#include "Referee_System.h"
#include "ramp.h"
#include "Control_GIMBAL_Task.h"
#include "Config.h"
#include "bsp_adc.h"
#include "lpf.h"
#define R 0.135
#define sin45 0.70710678118654752440084436210485
#define zero 4.83398438
#define encoder_angle 0.0439453125
void Init();
void mode();
void chassis_mode();
void chassis_cal();
void stop_detection();
void Chassis_off();
void Usart_Justfloat_Transmit(float SendValue1, float SendValue2, float SendValue3);
static void Power_Ctrl(void);
static int16_t first_clibrate = 1;
static int16_t first_t = 0, test_mode_trigger[4] = {0, 0, 0, 0};
static int16_t sustain_trigger[4] = {0, 0, 0, 0};
float voda_data[4];
YAW_Info_Typedef YAW_Info;
Chassis_Info_Typedef Chassis_Info;
PID_Info_TypeDef course_pid_al[4], course_pid_vy[4];
PID_Info_TypeDef advance_pid[4];
PID_Info_TypeDef follow_pid[2];
PID_Info_TypeDef shoot_pid[1];
PID_Info_TypeDef Power_Buffer;

Power_Ctrl_Typedef PowerCtrl_Info[2];
RLS_Info_TypeDef RLS_Power_Info;
Navagation_Info_Typedef Navagation;
void Vofa_JustFloat(float *_data, uint8_t _num);
test_Typedef test_F;
LowPassFilter1p_Info_TypeDef LowPassFilter1p[5];

float get_INS_yaw = 0;
float interim_x, interim_y;
float test_k_xy[2];

float vofa_data[5];
float steering_wheel[7][7] = {
	[advace] = {20, 0.1f, 0, 0, 20, 8000},
	[course_angle] = {75, 0, 0.1f, 0, 1000, 8000},
	[course_velctory] = {20, 0, 0, 0, 0, 12000},
};

float follow_pid_program[2][7] = {
	[0] = {5, 0, 0, 0, 0, 3000},
	[1] = {15, 0, 0, 0, 1000, 5000},

};
float shoot_pid_program[2][7] =
	{
		[0] = {15, 0, 0, 0, 1000, 10000},

};
float Power_Param[5] = {0, 0, 8, 0.0001, 5000};

float Power_Buffer_program[6] = {1, 0, 0, 0, 0, 100};
uint32_t sysclock = 0;
int16_t sysclock_symbol = 0;
void Control_Task(void const *argument)
{

	Init();
	TickType_t systick = 0;
	BSP_ADC_Init();
	for (;;)
	{
		systick = osKernelSysTick();
		Batter_Low_Power();
		mode();
		sysclock = HAL_GetTick();
		if ((sysclock == sysclock_can) && (Chassis_Info.Supercapacitor.Chassis_Power > 0.6))
			sysclock_symbol = 2;
		else if ((sysclock != sysclock_can) || (Chassis_Info.Supercapacitor.Chassis_Power < 0.8))
			sysclock_symbol = 1;
		// A_4
		// B_3
		// C_2
		// D_1
		Chassis_Info.trigger.now_state[0] = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_0);
		Chassis_Info.trigger.now_state[1] = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_2);
		Chassis_Info.trigger.now_state[2] = HAL_GPIO_ReadPin(GPIOE, GPIO_PIN_9);
		Chassis_Info.trigger.now_state[3] = HAL_GPIO_ReadPin(GPIOE, GPIO_PIN_13);

		if ((Chassis_Info.mode.symbol != OUT) && (remote_ctrl.rc_lost == 0))
		{
			chassis_mode();
			chassis_cal();
			if (Chassis_Info.need_clibrate == 2)
				Power_Ctrl();
		}
		else
		{
			Chassis_off();
		}
		Chassis_Info.trigger.last_state[0] = Chassis_Info.trigger.now_state[0];
		Chassis_Info.trigger.last_state[1] = Chassis_Info.trigger.now_state[1];
		Chassis_Info.trigger.last_state[2] = Chassis_Info.trigger.now_state[2];
		Chassis_Info.trigger.last_state[3] = Chassis_Info.trigger.now_state[3];
		// Usart_Justfloat_Transmit((PowerCtrl_Info[0].Power_Allin+PowerCtrl_Info[1].Power_Allin),Chassis_Info.Supercapacitor.Chassis_Power,Referee_System_Info.power_heat_data.buffer_energy);
		// Usart_Justfloat_Transmit(YAW_Info.target,UART_485_COMMUNICATE.yaw_angle,0);
		osDelay(1);
	}
}

void Init()
{
	Chassis_Info.Power_Max = 100;
	PowerCtrl_Info[0].K3 = 6.5;
	PowerCtrl_Info[0].Err_Lower = 0.01;
	PowerCtrl_Info[0].Err_Upper = 500;
	PowerCtrl_Info[1].K3 = 0.3;
	PowerCtrl_Info[1].Err_Lower = 0.001;
	PowerCtrl_Info[1].Err_Upper = 5000;
	RLS_Init(&RLS_Power_Info, 4, 1, 0.99999, 1e-5);
	RLS_Power_Info.Data.W[0] = 0.186395392;	   // 0.175686687;//0.163528457;   // 0.0439663775;
	RLS_Power_Info.Data.W[1] = 1.02327049e-05; // 3.57104509e-05;//4.77751246e-5; // 3.05288704e-05;
	RLS_Power_Info.Data.W[2] = 1.91065598;	   // 1.7671591;    // 0.266296327;
	RLS_Power_Info.Data.W[3] = 1.81414566e-06; // 1.462551534e-06; // 2.00417981e-6;

	//////////////
	PID_Init(&Power_Buffer, PID_POSITION, Power_Buffer_program);

	PID_Init(&shoot_pid[0], PID_POSITION, shoot_pid_program[0]);

	PID_Init(&follow_pid[0], PID_POSITION, follow_pid_program[0]);
	PID_Init(&follow_pid[1], PID_POSITION, follow_pid_program[1]);

	PID_Init(&course_pid_al[0], PID_POSITION, steering_wheel[course_angle]);
	PID_Init(&course_pid_vy[0], PID_POSITION, steering_wheel[course_velctory]);
	PID_Init(&advance_pid[0], PID_VELOCITY, steering_wheel[advace]);

	PID_Init(&course_pid_al[1], PID_POSITION, steering_wheel[course_angle]);
	PID_Init(&course_pid_vy[1], PID_POSITION, steering_wheel[course_velctory]);
	PID_Init(&advance_pid[1], PID_VELOCITY, steering_wheel[advace]);

	PID_Init(&course_pid_al[2], PID_POSITION, steering_wheel[course_angle]);
	PID_Init(&course_pid_vy[2], PID_POSITION, steering_wheel[course_velctory]);
	PID_Init(&advance_pid[2], PID_VELOCITY, steering_wheel[advace]);

	PID_Init(&course_pid_al[3], PID_POSITION, steering_wheel[course_angle]);
	PID_Init(&course_pid_vy[3], PID_POSITION, steering_wheel[course_velctory]);
	PID_Init(&advance_pid[3], PID_VELOCITY, steering_wheel[advace]);

	for (int i = 0; i < 4; i++)
	{
		Chassis_Info.turn_k[i] = 1;
		Chassis_Info.trigger.contin[0][i] = 0;
		Chassis_Info.trigger.contin[1][i] = 0;
		Chassis_Info.record_abs.angle_f[i] = 0;
		Chassis_Info.record_abs.angle_s[i] = 0;
		Chassis_Info.trigger.calibrate_symbol[i] = 0;
		Chassis_Info.record_abs.angle_zero[0][i] = 0;
		Chassis_Info.record_abs.angle_zero[1][i] = 0;
		Chassis_Info.record_abs.angle_zero[2][i] = 0;
		Chassis_Info.trigger.angle_to_adjust[i] = 0;
	}

	Chassis_Info.Ramp_k_y = 6.5;
	Chassis_Info.Ramp_k_x = 6.5;
	get_INS_yaw = 0;
	test_F.chassis_advace_limit[0] = 4000;
	test_F.chassis_advace_limit[1] = 3000;
	test_F.chassis_advace_limit[2] = 2000;
	test_F.chassis_advace_limit[3] = 1500;
	Chassis_Info.angle_v_k[0] = 1;
	Chassis_Info.angle_v_k[1] = 1;
	Chassis_Info.angle_v_k[2] = 1;
	Chassis_Info.angle_v_k[3] = 1;
	Chassis_Info.shoot.symbol = 0;
	Chassis_Info.shoot.time = 0;
	Chassis_Info.shoot.K_1 = 1;
}

void mode()
{

	if (remote_ctrl.rc.s[0] == 3)
	{
		if (remote_ctrl.rc.s[1] == 3)
			Chassis_Info.mode.symbol = Normal;
		else if (remote_ctrl.rc.s[1] == 1)
			Chassis_Info.mode.symbol = 2;
		else if (remote_ctrl.rc.s[1] == 2)
			Chassis_Info.mode.symbol = 3;
		else
			Chassis_Info.mode.symbol = OUT;
	}
	else if (remote_ctrl.rc.s[0] == 1)
	{
		if (remote_ctrl.rc.s[1] == 1)
			Chassis_Info.mode.symbol = 4; // navagation
		else
			Chassis_Info.mode.symbol = OUT;
	}
	else if (remote_ctrl.rc.s[0] == 2)
	{

		Chassis_Info.mode.symbol = OUT;
	}
	else
	{

		Chassis_Info.mode.symbol = OUT;
	}

	if ((Referee_System_Info.robot_status.mains_power_chassis_output == 1) && (sysclock_symbol == 2))
	{
		if (Chassis_Info.trigger.calibrate_symbol[0] == 1 && Chassis_Info.trigger.calibrate_symbol[1] == 1 && Chassis_Info.trigger.calibrate_symbol[2] == 1 && Chassis_Info.trigger.calibrate_symbol[3] == 1)
		{
			if (Chassis_Info.need_clibrate == 1)
				get_INS_yaw = INS_Info.Yaw_Angle;
			Chassis_Info.need_clibrate = 2;
		}
		else
			Chassis_Info.need_clibrate = 1;
	}
	else if ((Referee_System_Info.robot_status.mains_power_chassis_output == 0) || (Referee_System_Info.robot_status.current_HP == 0))
	{

		Chassis_Info.need_clibrate = 1;
		Chassis_Info.Wheel.advance[0] = 0;
		Chassis_Info.Wheel.advance[1] = 0;
		Chassis_Info.Wheel.advance[2] = 0;
		Chassis_Info.Wheel.advance[3] = 0;

		Chassis_Info.Wheel.course[0] = 0;
		Chassis_Info.Wheel.course[1] = 0;
		Chassis_Info.Wheel.course[2] = 0;
		Chassis_Info.Wheel.course[3] = 0;
		Chassis_Info.shoot.output = 0;

		for (int i = 0; i < 4; i++)
		{
			Chassis_Info.actual_error[i] = 0;
			Chassis_Info.trigger.contin[0][i] = 0;
			Chassis_Info.trigger.contin[1][i] = 0;
			Chassis_Info.record_abs.angle_f[i] = 0;
			Chassis_Info.record_abs.angle_s[i] = 0;
			Chassis_Info.trigger.calibrate_symbol[i] = 0;
			Chassis_Info.record_abs.angle_zero[0][i] = 0;
			Chassis_Info.record_abs.angle_zero[1][i] = 0;
			Chassis_Info.record_abs.angle_zero[2][i] = 0;
			Chassis_Info.trigger.angle_to_adjust[i] = 0;
			Chassis_Info.angle[i] = 0;
			Chassis_Info.advace.target[i] = 0;
			test_mode_trigger[i] = 0;
			sustain_trigger[i] = 0;
		}
		// YAW_Info.target=yaw_angle;
		UART_485_COMMUNICATE.last_yaw_minipc = UART_485_COMMUNICATE.yaw_angle;
		first_t = 0;
		get_INS_yaw = 0;
	}
}

void chassis_mode()
{

	YAW_Info.angle_differ[0] = YAW_MOTOR[0].Data.angle - (133.374023);
	YAW_Info.angle_differ[1] = (get_INS_yaw - INS_Info.Yaw_Angle);

	if (YAW_Info.angle_differ[0] >= 180)
		YAW_Info.angle_differ[0] -= 360;
	else if (YAW_Info.angle_differ[0] <= -180)
		YAW_Info.angle_differ[0] += 360;

	if (YAW_Info.angle_differ[1] >= 180)
		YAW_Info.angle_differ[1] -= 360;
	else if (YAW_Info.angle_differ[1] <= -180)
		YAW_Info.angle_differ[1] += 360;

	if (Chassis_Info.need_clibrate == 1)
	{
		Chassis_Info.Vx = 0;
		Chassis_Info.Vw = 0;
		Chassis_Info.Vy = 0;
		if (first_t == 0)
		{
			for (int t = 0; t < 4; t++)
			{
				if (Chassis_Info.trigger.now_state[t] == 0)
					test_mode_trigger[t] = 1;
				else if (Chassis_Info.trigger.now_state[t] == 1)
				{
					test_mode_trigger[t] = 2;
				}
			}
			first_t = 1;
		}
	}
	else if (Chassis_Info.need_clibrate == 2)
	{
		if (Chassis_Info.mode.symbol == Normal)
		{

			f_PID_Calculate(&follow_pid[0], 0, YAW_Info.angle_differ[0]);
			 Chassis_Info.Vw = f_PID_Calculate(&follow_pid[1], follow_pid[0].Output, YAW_MOTOR[0].Data.velocity);

			//    interim_x=remote_ctrl.rc.ch[3]*4;
			//		interim_y=remote_ctrl.rc.ch[2]*4;
			Chassis_Info.Vy = f_Ramp_Calc(Chassis_Info.Vy, remote_ctrl.rc.ch[2] * 7, Chassis_Info.Ramp_k_y);
			Chassis_Info.Vx = f_Ramp_Calc(Chassis_Info.Vx, remote_ctrl.rc.ch[3] * 7, Chassis_Info.Ramp_k_x);

			//	  Chassis_Info.Vy=(-arm_sin_f32(YAW_Info.angle_differ[0]*DegreesToRadians)*interim_x+ arm_cos_f32((YAW_Info.angle_differ[0])*DegreesToRadians)*interim_y);
			//		Chassis_Info.Vx=(arm_cos_f32((YAW_Info.angle_differ[0])*DegreesToRadians)*interim_x + arm_sin_f32((YAW_Info.angle_differ[0])*DegreesToRadians)*interim_y);
			//	  Chassis_Info.Vw=4000;

			fire_choose();
			if (remote_ctrl.rc.ch[4] != 0)
			{

				Chassis_Info.shoot.target = Chassis_Info.shoot.Heat.BulletFeed;
			}
			else
				Chassis_Info.shoot.target = 0;
		}
		else if (Chassis_Info.mode.symbol == Auto_aim)
		{
			///////////////////////////////////////////////////////////////

//			interim_x = remote_ctrl.rc.ch[3] * 5;
//			interim_y = remote_ctrl.rc.ch[2] * 5;

//			Chassis_Info.Vy = (-arm_sin_f32(YAW_Info.angle_differ[0] * DegreesToRadians) * interim_x + arm_cos_f32((YAW_Info.angle_differ[0]) * DegreesToRadians) * interim_y);
//			Chassis_Info.Vx = (arm_cos_f32((YAW_Info.angle_differ[0]) * DegreesToRadians) * interim_x + arm_sin_f32((YAW_Info.angle_differ[0]) * DegreesToRadians) * interim_y);
//			Chassis_Info.Vw = 6000;

			///////////////////////////////////////////////////////////////
										fire_choose();
								if((UART_485_COMMUNICATE.fire==1)&&(remote_ctrl.rc.ch[4]>50))
							{
								//fire_choose();
									Chassis_Info.shoot.target=Chassis_Info.shoot.Heat.BulletFeed;
								}
			        else
								Chassis_Info.shoot.target=0;
		}

		else if (Chassis_Info.mode.symbol == 4)
		{

			//		 if(((Referee_System_Info.rfid_status.rfid_status&0x800000)>>23)==1)
			//		 {

			//        interim_x=Navagation.Vx*5500;
			//        interim_y=-Navagation.Vy*5500;

			//	  Chassis_Info.Vy=(-arm_sin_f32(YAW_Info.angle_differ[0]*DegreesToRadians)*interim_x+ arm_cos_f32((YAW_Info.angle_differ[0])*DegreesToRadians)*interim_y);
			//		Chassis_Info.Vx=(arm_cos_f32((YAW_Info.angle_differ[0])*DegreesToRadians)*interim_x + arm_sin_f32((YAW_Info.angle_differ[0])*DegreesToRadians)*interim_y);
			//	  Chassis_Info.Vw=2800;
			//
			//		 }

			///////////////////////////////////////
//if(Referee_System_Info.game_status.game_progress==4){
			if(Navagation.spin==0)
			{
			
			Chassis_Info.Vy = f_Ramp_Calc(Chassis_Info.Vy, -Navagation.Vy * 1000, Chassis_Info.Ramp_k_y);
			Chassis_Info.Vx = f_Ramp_Calc(Chassis_Info.Vx, Navagation.Vx * 1000, Chassis_Info.Ramp_k_x);
				
			}
		else
        if(Navagation.spin==1)
				{
				
			        interim_x=Navagation.Vx*1000;
			        interim_y=-Navagation.Vy*1000;

			  	  Chassis_Info.Vy=(-arm_sin_f32(YAW_Info.angle_differ[1]*DegreesToRadians)*interim_x+ arm_cos_f32((YAW_Info.angle_differ[1])*DegreesToRadians)*interim_y);
			  		Chassis_Info.Vx=(arm_cos_f32((YAW_Info.angle_differ[1])*DegreesToRadians)*interim_x + arm_sin_f32((YAW_Info.angle_differ[1])*DegreesToRadians)*interim_y);
			  	  Chassis_Info.Vw=2000;
				
				
				
				
				}					
			
			//        interim_x=Navagation.Vx*1000;
			//       interim_y=-Navagation.Vy*1000;

			//		  Chassis_Info.Vy=(-arm_sin_f32(YAW_Info.angle_differ[1]*DegreesToRadians)*interim_x+ arm_cos_f32((YAW_Info.angle_differ[1])*DegreesToRadians)*interim_y);
			//		Chassis_Info.Vx=(arm_cos_f32((YAW_Info.angle_differ[1])*DegreesToRadians)*interim_x + arm_sin_f32((YAW_Info.angle_differ[1])*DegreesToRadians)*interim_y);
			//	  Chassis_Info.Vw=2000;
			////////////////////////////////////
		}
	}

	if ((fabs(Chassis_Info.Vx) <= 0.5))
	{
		Chassis_Info.Vx = 0;
	}
	if ((fabs(Chassis_Info.Vy) <= 0.5))
	{
		Chassis_Info.Vy = 0;
	}

	////////////////////////////////////////////////////////////////

	Chassis_Info.angle[0] = atan2f((Chassis_Info.Vx - Chassis_Info.Vw * sin45 * R), (Chassis_Info.Vy + Chassis_Info.Vw * sin45 * R)) * RadiansToDegrees;
	Chassis_Info.angle[1] = atan2f((Chassis_Info.Vx + Chassis_Info.Vw * sin45 * R), (Chassis_Info.Vy + Chassis_Info.Vw * sin45 * R)) * RadiansToDegrees;
	Chassis_Info.angle[2] = atan2f((Chassis_Info.Vx + Chassis_Info.Vw * sin45 * R), (Chassis_Info.Vy - Chassis_Info.Vw * sin45 * R)) * RadiansToDegrees;
	Chassis_Info.angle[3] = atan2f((Chassis_Info.Vx - Chassis_Info.Vw * sin45 * R), (Chassis_Info.Vy - Chassis_Info.Vw * sin45 * R)) * RadiansToDegrees;

	Chassis_Info.Fbangle[0] = Chassis_Info.angle[0];
	Chassis_Info.Fbangle[1] = Chassis_Info.angle[1];
	Chassis_Info.Fbangle[2] = Chassis_Info.angle[2];
	Chassis_Info.Fbangle[3] = Chassis_Info.angle[3];

	Chassis_Info.advace.target[0] = sqrtf(powf(Chassis_Info.Vx - Chassis_Info.Vw * sin45, 2.f) + powf(Chassis_Info.Vy - Chassis_Info.Vw * sin45, 2.f));
	Chassis_Info.advace.target[1] = sqrtf(powf(Chassis_Info.Vx - Chassis_Info.Vw * sin45, 2.f) + powf(Chassis_Info.Vy + Chassis_Info.Vw * sin45, 2.f));
	Chassis_Info.advace.target[2] = sqrtf(powf(Chassis_Info.Vx + Chassis_Info.Vw * sin45, 2.f) + powf(Chassis_Info.Vy + Chassis_Info.Vw * sin45, 2.f));
	Chassis_Info.advace.target[3] = sqrtf(powf(Chassis_Info.Vx + Chassis_Info.Vw * sin45, 2.f) + powf(Chassis_Info.Vy - Chassis_Info.Vw * sin45, 2.f));

	if ((fabs(Chassis_Info.Vx) <= 0.5) && (fabs(Chassis_Info.Vy) <= 0.5) && (fabs(Chassis_Info.Vw) <= 2.5))

	{
		Chassis_Info.advace.target[0] = 0;
		Chassis_Info.advace.target[1] = 0;
		Chassis_Info.advace.target[2] = 0;
		Chassis_Info.advace.target[3] = 0;

		Chassis_Info.angle[0] = Chassis_Info.Fbangle[0];
		Chassis_Info.angle[1] = Chassis_Info.Fbangle[1];
		Chassis_Info.angle[2] = Chassis_Info.Fbangle[2];
		Chassis_Info.angle[3] = Chassis_Info.Fbangle[3];
	}
}

void chassis_cal()
{

	if (Chassis_Info.need_clibrate == 1)
	{

		Chassis_Info.advace.target[0] = 0;
		Chassis_Info.advace.target[1] = 0;
		Chassis_Info.advace.target[2] = 0;
		Chassis_Info.advace.target[3] = 0;

		if ((Chassis_Info.trigger.last_state[0] == 0 && Chassis_Info.trigger.now_state[0] == 1))
		{
			if (Chassis_Info.trigger.calibrate_symbol[0] == 0)
				Chassis_Info.trigger.contin[0][0]++;
		}
		if ((Chassis_Info.trigger.last_state[1] == 0 && Chassis_Info.trigger.now_state[1] == 1))
		{
			if (Chassis_Info.trigger.calibrate_symbol[1] == 0)
				Chassis_Info.trigger.contin[0][1]++;
		}
		if ((Chassis_Info.trigger.last_state[2] == 0 && Chassis_Info.trigger.now_state[2] == 1))
		{
			if (Chassis_Info.trigger.calibrate_symbol[2] == 0)
				Chassis_Info.trigger.contin[0][2]++;
		}
		if ((Chassis_Info.trigger.last_state[3] == 0 && Chassis_Info.trigger.now_state[3] == 1))
		{
			if (Chassis_Info.trigger.calibrate_symbol[3] == 0)
				Chassis_Info.trigger.contin[0][3]++;
		}

		/////////////////////////////////////////////////////////////////
		if ((Chassis_Info.trigger.last_state[0] == 1 && Chassis_Info.trigger.now_state[0] == 0))
		{
			if (Chassis_Info.trigger.calibrate_symbol[0] == 0)
				Chassis_Info.trigger.contin[1][0]++;
		}
		if ((Chassis_Info.trigger.last_state[1] == 1 && Chassis_Info.trigger.now_state[1] == 0))
		{
			if (Chassis_Info.trigger.calibrate_symbol[1] == 0)
				Chassis_Info.trigger.contin[1][1]++;
		}
		if ((Chassis_Info.trigger.last_state[2] == 1 && Chassis_Info.trigger.now_state[2] == 0))
		{
			if (Chassis_Info.trigger.calibrate_symbol[2] == 0)
				Chassis_Info.trigger.contin[1][2]++;
		}
		if ((Chassis_Info.trigger.last_state[3] == 1 && Chassis_Info.trigger.now_state[3] == 0))
		{
			if (Chassis_Info.trigger.calibrate_symbol[3] == 0)
				Chassis_Info.trigger.contin[1][3]++;
		}

		for (int i = 0; i < 4; i++)
		{
			if (Chassis_Info.trigger.calibrate_symbol[i] == 0)
			{
				if (test_mode_trigger[i] == 1)
				{

					if (Chassis_Info.trigger.contin[0][i] == 1)
						Chassis_Info.record_abs.angle_f[i] = Motor_Course[i].Data.angle;
					else if (Chassis_Info.trigger.contin[0][i] == 2)
					{

						Chassis_Info.record_abs.angle_s[i] = Motor_Course[i].Data.angle;
						Chassis_Info.record_abs.angle_zero[0][i] = (Chassis_Info.record_abs.angle_s[i] + Chassis_Info.record_abs.angle_f[i]) * 0.5f;
					}
				}
				else if (test_mode_trigger[i] == 2)
				{
					if (Chassis_Info.trigger.contin[0][i] == 1)
						Chassis_Info.record_abs.angle_f[i] = Motor_Course[i].Data.angle;
					else if (Chassis_Info.trigger.contin[0][i] == 2)
					{

						Chassis_Info.record_abs.angle_s[i] = Motor_Course[i].Data.angle;
						Chassis_Info.record_abs.angle_zero[0][i] = (Chassis_Info.record_abs.angle_s[i] + Chassis_Info.record_abs.angle_f[i]) * 0.5f;
					}
				}
			}
		}

		/////////////////////////////
		for (int k = 0; k <= 3; k++)
		{
			if (test_mode_trigger[k] == 1)
			{

				if ((Chassis_Info.trigger.contin[0][k] <= 1) && (Chassis_Info.trigger.contin[1][k] < 1))
				{
					Chassis_Info.trigger.angle_to_adjust[k] += 0.62;
				}
				else if ((Chassis_Info.trigger.contin[0][k] == 1) && (Chassis_Info.trigger.contin[1][k] == 1))
				{

					Chassis_Info.trigger.angle_to_adjust[k] -= 0.64;
				}
				else if (Chassis_Info.trigger.contin[0][k] == 2)
				{

					Chassis_Info.trigger.calibrate_symbol[k] = 1;
				}
			}
			else if (test_mode_trigger[k] == 2)
			{

				if ((Chassis_Info.trigger.contin[0][k] <= 1) && (Chassis_Info.trigger.contin[1][k] < 2))
				{
					Chassis_Info.trigger.angle_to_adjust[k] += 0.82;
				}
				else if ((Chassis_Info.trigger.contin[1][k] == 2) && (Chassis_Info.trigger.contin[0][k] == 1))
				{
					Chassis_Info.trigger.angle_to_adjust[k] -= 0.52;
				}
				else if ((Chassis_Info.trigger.contin[1][k] == 2) && (Chassis_Info.trigger.contin[0][k] == 2))
				{

					Chassis_Info.trigger.calibrate_symbol[k] = 1;
				}
			}
		}
	}

	if (Chassis_Info.need_clibrate == 2)
	{
		if (Chassis_Info.mode.symbol == Normal || Chassis_Info.mode.symbol == Auto_aim || Chassis_Info.mode.symbol == Independent)
		{
			Chassis_Info.trigger.angle_to_adjust[0] = 0;
			Chassis_Info.trigger.angle_to_adjust[1] = 0;
			Chassis_Info.trigger.angle_to_adjust[2] = 0;
			Chassis_Info.trigger.angle_to_adjust[3] = 0;

			Chassis_Info.actual_error[0] = (Chassis_Info.angle[0] + Chassis_Info.record_abs.angle_zero[0][0] - Motor_Course[0].Data.angle);
			Chassis_Info.actual_error[1] = (Chassis_Info.angle[1] + Chassis_Info.record_abs.angle_zero[0][1] - Motor_Course[1].Data.angle);
			Chassis_Info.actual_error[2] = (Chassis_Info.angle[2] + Chassis_Info.record_abs.angle_zero[0][2] - Motor_Course[2].Data.angle);
			Chassis_Info.actual_error[3] = (Chassis_Info.angle[3] + Chassis_Info.record_abs.angle_zero[0][3] - Motor_Course[3].Data.angle);

			if (Chassis_Info.actual_error[0] > 180)
			{
				Chassis_Info.actual_error[0] -= 360;
			}
			else if (Chassis_Info.actual_error[0] < -180)
			{
				Chassis_Info.actual_error[0] += 360;
			}

			if (Chassis_Info.actual_error[1] > 180)
				Chassis_Info.actual_error[1] -= 360;
			else if (Chassis_Info.actual_error[1] < -180)
				Chassis_Info.actual_error[1] += 360;

			if (Chassis_Info.actual_error[2] > 180)
				Chassis_Info.actual_error[2] -= 360;
			else if (Chassis_Info.actual_error[2] < -180)
				Chassis_Info.actual_error[2] += 360;

			if (Chassis_Info.actual_error[3] > 180)
				Chassis_Info.actual_error[3] -= 360;
			else if (Chassis_Info.actual_error[3] < -180)
				Chassis_Info.actual_error[3] += 360;

			if (Chassis_Info.actual_error[0] > 90)
			{
				Chassis_Info.actual_error[0] -= 180;
				Chassis_Info.turn_k[0] = -1;
			}
			else if (Chassis_Info.actual_error[0] < -90)
			{
				Chassis_Info.actual_error[0] += 180;
				Chassis_Info.turn_k[0] = -1;
			}
			else
				Chassis_Info.turn_k[0] = 1;

			if (Chassis_Info.actual_error[1] > 90)
			{
				Chassis_Info.actual_error[1] -= 180;
				Chassis_Info.turn_k[1] = -1;
			}
			else if (Chassis_Info.actual_error[1] < -90)
			{
				Chassis_Info.actual_error[1] += 180;
				Chassis_Info.turn_k[1] = -1;
			}
			else
				Chassis_Info.turn_k[1] = 1;

			if (Chassis_Info.actual_error[2] > 90)
			{
				Chassis_Info.actual_error[2] -= 180;
				Chassis_Info.turn_k[2] = -1;
			}
			else if (Chassis_Info.actual_error[2] < -90)
			{
				Chassis_Info.actual_error[2] += 180;
				Chassis_Info.turn_k[2] = -1;
			}
			else
				Chassis_Info.turn_k[2] = 1;

			if (Chassis_Info.actual_error[3] > 90)
			{
				Chassis_Info.actual_error[3] -= 180;
				Chassis_Info.turn_k[3] = -1;
			}
			else if (Chassis_Info.actual_error[3] < -90)
			{
				Chassis_Info.actual_error[3] += 180;
				Chassis_Info.turn_k[3] = -1;
			}
			else
				Chassis_Info.turn_k[3] = 1;

			f_PID_Calculate(&course_pid_al[0], Chassis_Info.actual_error[0], 0);
			Chassis_Info.Wheel.course[0] = f_PID_Calculate(&course_pid_vy[0], course_pid_al[0].Output, Motor_Course[0].Data.velocity);

			f_PID_Calculate(&course_pid_al[1], Chassis_Info.actual_error[1], 0);
			Chassis_Info.Wheel.course[1] = f_PID_Calculate(&course_pid_vy[1], course_pid_al[1].Output, Motor_Course[1].Data.velocity);

			f_PID_Calculate(&course_pid_al[2], Chassis_Info.actual_error[2], 0);
			Chassis_Info.Wheel.course[2] = f_PID_Calculate(&course_pid_vy[2], course_pid_al[2].Output, Motor_Course[2].Data.velocity);

			f_PID_Calculate(&course_pid_al[3], Chassis_Info.actual_error[3], 0);
			Chassis_Info.Wheel.course[3] = f_PID_Calculate(&course_pid_vy[3], course_pid_al[3].Output, Motor_Course[3].Data.velocity);
		}
	}

	if (Chassis_Info.need_clibrate == 1)
	{
		for (int i = 0; i < 4; i++)
		{
			if (Chassis_Info.trigger.calibrate_symbol[i] == 1)
			{
				Chassis_Info.trigger.angle_to_adjust[i] = 0;
			}
			else if (Chassis_Info.trigger.calibrate_symbol[i] == 0)
			{

				Chassis_Info.record_abs.angle_zero[0][i] = 0;
			}
			Chassis_Info.actual_error[i] = (Chassis_Info.trigger.angle_to_adjust[i] + Chassis_Info.record_abs.angle_zero[0][i] - Motor_Course[i].Data.angle);
			if (Chassis_Info.actual_error[i] > 180)
				Chassis_Info.actual_error[i] -= 360;
			else if (Chassis_Info.actual_error[i] < -180)
				Chassis_Info.actual_error[i] += 360;

			f_PID_Calculate(&course_pid_al[i], Chassis_Info.actual_error[i], 0);
			Chassis_Info.Wheel.course[i] = f_PID_Calculate(&course_pid_vy[i], course_pid_al[i].Output, Motor_Course[i].Data.velocity);
		}
	}

	Chassis_Info.Wheel.advance[0] = f_PID_Calculate(&advance_pid[0], Chassis_Info.advace.target[0] * Chassis_Info.turn_k[0], Motor_advance[0].Data.velocity);
	Chassis_Info.Wheel.advance[1] = f_PID_Calculate(&advance_pid[1], Chassis_Info.advace.target[1] * Chassis_Info.turn_k[1], Motor_advance[1].Data.velocity);
	Chassis_Info.Wheel.advance[2] = f_PID_Calculate(&advance_pid[2], -Chassis_Info.advace.target[2] * Chassis_Info.turn_k[2], Motor_advance[2].Data.velocity);
	Chassis_Info.Wheel.advance[3] = f_PID_Calculate(&advance_pid[3], Chassis_Info.advace.target[3] * Chassis_Info.turn_k[3], Motor_advance[3].Data.velocity);
	stop_detection();
	Chassis_Info.shoot.output = f_PID_Calculate(&shoot_pid[0], Chassis_Info.shoot.target * Chassis_Info.shoot.K_1, Shoot_MOTOR[0].Data.velocity);
}
void stop_detection()
{
	Chassis_Info.shoot.K_1 = 1;
	if ((Shoot_MOTOR[0].Data.current < -9000) && (Chassis_Info.shoot.symbol == 0))
	{
		Chassis_Info.shoot.time++;
		if (Chassis_Info.shoot.time > 1000)
		{
			Chassis_Info.shoot.time = 0;
			Chassis_Info.shoot.symbol = 1;
		}
	}

	if (Chassis_Info.shoot.symbol == 1)
	{
		Chassis_Info.shoot.back_time++;
		Chassis_Info.shoot.K_1 = -1;
		if ((Shoot_MOTOR[0].Data.current > 9000) || (Chassis_Info.shoot.back_time > 300))
		{
			Chassis_Info.shoot.symbol = 0;
			Chassis_Info.shoot.back_time = 0;
		}
	}
}

void Chassis_off()
{
	Chassis_Info.Wheel.advance[0] = 0;
	Chassis_Info.Wheel.advance[1] = 0;
	Chassis_Info.Wheel.advance[2] = 0;
	Chassis_Info.Wheel.advance[3] = 0;

	Chassis_Info.Wheel.course[0] = 0;
	Chassis_Info.Wheel.course[1] = 0;
	Chassis_Info.Wheel.course[2] = 0;
	Chassis_Info.Wheel.course[3] = 0;
	Chassis_Info.shoot.output = 0;

	for (int i = 0; i < 4; i++)
	{
		Chassis_Info.actual_error[i] = 0;
		Chassis_Info.trigger.contin[0][i] = 0;
		Chassis_Info.trigger.contin[1][i] = 0;
		Chassis_Info.record_abs.angle_f[i] = 0;
		Chassis_Info.record_abs.angle_s[i] = 0;
		Chassis_Info.trigger.calibrate_symbol[i] = 0;
		Chassis_Info.record_abs.angle_zero[0][i] = 0;
		Chassis_Info.record_abs.angle_zero[1][i] = 0;
		Chassis_Info.record_abs.angle_zero[2][i] = 0;
		Chassis_Info.trigger.angle_to_adjust[i] = 0;
		Chassis_Info.angle[i] = 0;
		Chassis_Info.advace.target[i] = 0;
		test_mode_trigger[i] = 0;
		sustain_trigger[i] = 0;
	}
	// YAW_Info.target=yaw_angle;
	UART_485_COMMUNICATE.last_yaw_minipc = UART_485_COMMUNICATE.yaw_angle;
	first_t = 0;
	get_INS_yaw = 0;
}

void Power_Ctrl()
{
	if (Referee_System_Info.power_heat_data.buffer_energy < 55)
	{

		Chassis_Info.Power_Max = Referee_System_Info.robot_status.chassis_power_limit - f_PID_Calculate(&Power_Buffer, 60, Referee_System_Info.power_heat_data.buffer_energy);
	}
	else if (Referee_System_Info.power_heat_data.buffer_energy >= 55)
		Chassis_Info.Power_Max = Referee_System_Info.robot_status.chassis_power_limit;

	VAL_LIMIT(Chassis_Info.Power_Max, 0, 100);

	for (int i = 0; i < 4; i++)
	{
		PowerCtrl_Info[0].Target.Omiga[i] = (Motor_Course[i].Data.velocity);
		PowerCtrl_Info[0].Target.Torque[i] = ((Motor_Course[i].Data.current) * 1.907e-5);
		PowerCtrl_Info[0].Target.Omiga_2[i] = powf(PowerCtrl_Info[0].Target.Omiga[i], 2.f);
		PowerCtrl_Info[0].Target.Torque_2[i] = powf(PowerCtrl_Info[0].Target.Torque[i], 2.f);

		PowerCtrl_Info[0].Target.Power_In[i] = (PowerCtrl_Info[0].K1 * PowerCtrl_Info[0].Target.Torque_2[i] + PowerCtrl_Info[0].K2 * PowerCtrl_Info[0].Target.Omiga_2[i] + PowerCtrl_Info[0].Target.Omiga[i] / 9.55f * PowerCtrl_Info[0].Target.Torque[i]);

		PowerCtrl_Info[1].Target.Omiga[i] = (Motor_advance[i].Data.velocity);
		PowerCtrl_Info[1].Target.Torque[i] = ((Motor_advance[i].Data.current) * 1.907e-5);
		PowerCtrl_Info[1].Target.Omiga_2[i] = powf(PowerCtrl_Info[1].Target.Omiga[i], 2.f);
		PowerCtrl_Info[1].Target.Torque_2[i] = powf(PowerCtrl_Info[1].Target.Torque[i], 2.f);

		PowerCtrl_Info[1].Target.Power_In[i] = (PowerCtrl_Info[1].K1 * PowerCtrl_Info[1].Target.Torque_2[i] + PowerCtrl_Info[1].K2 * PowerCtrl_Info[1].Target.Omiga_2[i] + PowerCtrl_Info[1].Target.Omiga[i] / 9.55f * PowerCtrl_Info[1].Target.Torque[i]);
	}

	PowerCtrl_Info[0].Sum.Torque2_Sum = PowerCtrl_Info[0].Target.Torque_2[0] + PowerCtrl_Info[0].Target.Torque_2[1] + PowerCtrl_Info[0].Target.Torque_2[2] + PowerCtrl_Info[0].Target.Torque_2[3];
	PowerCtrl_Info[0].Sum.Omiga2_Sum = PowerCtrl_Info[0].Target.Omiga_2[0] + PowerCtrl_Info[0].Target.Omiga_2[1] + PowerCtrl_Info[0].Target.Omiga_2[2] + PowerCtrl_Info[0].Target.Omiga_2[3];
	PowerCtrl_Info[0].Sum.Power_Sum = PowerCtrl_Info[0].Target.Power_In[0] + PowerCtrl_Info[0].Target.Power_In[1] + PowerCtrl_Info[0].Target.Power_In[2] + PowerCtrl_Info[0].Target.Power_In[3] + PowerCtrl_Info[0].K3;
	PowerCtrl_Info[0].Power_Allin = PowerCtrl_Info[0].Sum.Power_Sum;
	PowerCtrl_Info[0].Power_Max = 0.8 * (Chassis_Info.Power_Max);
	;
	VAL_LIMIT(PowerCtrl_Info[0].Power_Allin, -PowerCtrl_Info[0].Power_Max, PowerCtrl_Info[0].Power_Max);

	PowerCtrl_Info[1].Sum.Torque2_Sum = PowerCtrl_Info[1].Target.Torque_2[0] + PowerCtrl_Info[1].Target.Torque_2[1] + PowerCtrl_Info[1].Target.Torque_2[2] + PowerCtrl_Info[1].Target.Torque_2[3];
	PowerCtrl_Info[1].Sum.Omiga2_Sum = PowerCtrl_Info[1].Target.Omiga_2[0] + PowerCtrl_Info[1].Target.Omiga_2[1] + PowerCtrl_Info[1].Target.Omiga_2[2] + PowerCtrl_Info[1].Target.Omiga_2[3];
	PowerCtrl_Info[1].Sum.Power_Sum = PowerCtrl_Info[1].Target.Power_In[0] + PowerCtrl_Info[1].Target.Power_In[1] + PowerCtrl_Info[1].Target.Power_In[2] + PowerCtrl_Info[1].Target.Power_In[3] + PowerCtrl_Info[1].K3;
	PowerCtrl_Info[1].Power_Allin = PowerCtrl_Info[1].Sum.Power_Sum;
	PowerCtrl_Info[1].Power_Max = Chassis_Info.Power_Max - fabs(PowerCtrl_Info[0].Power_Allin);
	VAL_LIMIT(PowerCtrl_Info[1].Power_Allin, -PowerCtrl_Info[1].Power_Max, PowerCtrl_Info[1].Power_Max);

	RLS_Power_Info.Data.U[0] = PowerCtrl_Info[0].Power_Allin + PowerCtrl_Info[1].Power_Allin;
	RLS_Power_Info.Data.Y[0] = Chassis_Info.Supercapacitor.Chassis_Power;
	RLS_Power_Info.Data.X[0] = PowerCtrl_Info[0].Sum.Torque2_Sum;
	RLS_Power_Info.Data.X[1] = PowerCtrl_Info[0].Sum.Omiga2_Sum;
	RLS_Power_Info.Data.X[2] = PowerCtrl_Info[1].Sum.Torque2_Sum;
	RLS_Power_Info.Data.X[3] = PowerCtrl_Info[1].Sum.Omiga2_Sum;
	if (Chassis_Info.Supercapacitor.flag == true)
	{
		// RLS_Update(&RLS_Power_Info);
		Chassis_Info.Supercapacitor.flag = false;
	}
	PowerCtrl_Info[0].K1 = RLS_Power_Info.Data.W[0];
	PowerCtrl_Info[0].K2 = RLS_Power_Info.Data.W[1];
	PowerCtrl_Info[1].K1 = RLS_Power_Info.Data.W[2];
	PowerCtrl_Info[1].K2 = RLS_Power_Info.Data.W[3];

	PowerCtrl_Info[0].Sum.Err_Sum = fabsf(course_pid_vy[0].Err[0]) + fabsf(course_pid_vy[1].Err[0]) + fabsf(course_pid_vy[2].Err[0]) + fabsf(course_pid_vy[3].Err[0]);
	PowerCtrl_Info[1].Sum.Err_Sum = fabsf(advance_pid[0].Err[0]) + fabsf(advance_pid[1].Err[0]) + fabsf(advance_pid[2].Err[0]) + fabsf(advance_pid[3].Err[0]);

	for (int i = 0; i < 4; i++)
		PowerCtrl_Info[0].Err[i] = course_pid_vy[i].Err[0];
	// ����PID���
	PowerCtrl_Info[0].Sum.Err_Sum = fabsf(PowerCtrl_Info[0].Err[0]) + fabsf(PowerCtrl_Info[0].Err[1]) + fabsf(PowerCtrl_Info[0].Err[2]) + fabsf(PowerCtrl_Info[0].Err[3]);
	// ����PID����
	if (PowerCtrl_Info[0].Sum.Err_Sum > PowerCtrl_Info[0].Err_Upper)
		PowerCtrl_Info[0].K = 1;
	else if (PowerCtrl_Info[0].Sum.Err_Sum < PowerCtrl_Info[0].Err_Lower)
		PowerCtrl_Info[0].K = 0;
	else
		PowerCtrl_Info[0].K = (PowerCtrl_Info[0].Sum.Err_Sum - PowerCtrl_Info[0].Err_Lower) / (PowerCtrl_Info[0].Err_Upper - PowerCtrl_Info[0].Err_Lower);

	for (int i = 0; i < 4; i++)
		PowerCtrl_Info[1].Err[i] = advance_pid[i].Err[0];
	// ����PID���
	PowerCtrl_Info[1].Sum.Err_Sum = fabsf(PowerCtrl_Info[1].Err[0]) + fabsf(PowerCtrl_Info[1].Err[1]) + fabsf(PowerCtrl_Info[1].Err[2]) + fabsf(PowerCtrl_Info[1].Err[3]);
	// ����PID����
	if (PowerCtrl_Info[1].Sum.Err_Sum > PowerCtrl_Info[1].Err_Upper)
		PowerCtrl_Info[1].K = 1;
	else if (PowerCtrl_Info[0].Sum.Err_Sum < PowerCtrl_Info[1].Err_Lower)
		PowerCtrl_Info[1].K = 0;
	else
		PowerCtrl_Info[1].K = (PowerCtrl_Info[1].Sum.Err_Sum - PowerCtrl_Info[1].Err_Lower) / (PowerCtrl_Info[1].Err_Upper - PowerCtrl_Info[1].Err_Lower);
	// �����������K

	for (int i = 0; i < 4; i++)
	{
		PowerCtrl_Info[0].Menbership[i] = (PowerCtrl_Info[0].K * (fabs(PowerCtrl_Info[0].Err[i]) / PowerCtrl_Info[0].Sum.Err_Sum) + (1 - PowerCtrl_Info[0].K) * (fabs(PowerCtrl_Info[0].Target.Power_In[i]) / PowerCtrl_Info[0].Sum.Power_Sum));
		VAL_LIMIT(PowerCtrl_Info[0].Menbership[i], 0, 1);
		PowerCtrl_Info[1].Menbership[i] = (PowerCtrl_Info[1].K * (fabs(PowerCtrl_Info[1].Err[i]) / PowerCtrl_Info[1].Sum.Err_Sum) + (1 - PowerCtrl_Info[1].K) * (fabs(PowerCtrl_Info[1].Target.Power_In[i]) / PowerCtrl_Info[1].Sum.Power_Sum));
		VAL_LIMIT(PowerCtrl_Info[1].Menbership[i], 0, 1);
		PowerCtrl_Info[0].Power_Limit[i] = PowerCtrl_Info[0].Menbership[i] * PowerCtrl_Info[0].Power_Allin; // �ۿƴ�P����
		PowerCtrl_Info[1].Power_Limit[i] = PowerCtrl_Info[1].Menbership[i] * PowerCtrl_Info[1].Power_Allin; // �ۿƴ�P����
	}

	if (PowerCtrl_Info[0].Sum.Power_Sum >= PowerCtrl_Info[0].Power_Max)
	{

		for (int i = 0; i < 4; i++)
		{
			PowerCtrl_Info[0].A = PowerCtrl_Info[0].K1;
			PowerCtrl_Info[0].B = PowerCtrl_Info[0].Target.Omiga[i] / 9.55f;
			PowerCtrl_Info[0].C = PowerCtrl_Info[0].Target.Omiga_2[i] * PowerCtrl_Info[0].K2 + PowerCtrl_Info[0].K3 - PowerCtrl_Info[0].Power_Limit[i];
			PowerCtrl_Info[0].Delta = powf(PowerCtrl_Info[0].B, 2.f) - 4 * PowerCtrl_Info[0].A * PowerCtrl_Info[0].C;
			if (isnan(PowerCtrl_Info[0].Delta) == 1 || isinf(PowerCtrl_Info[0].Delta) == 1)
				PowerCtrl_Info[0].Delta = 0;
			if (PowerCtrl_Info[0].Delta >= 0)
			{
				PowerCtrl_Info[0].Sqrt = sqrtf(PowerCtrl_Info[0].Delta);
				if (course_pid_vy[i].Output >= 0)
				{
					PowerCtrl_Info[0].Torque[i] = (-PowerCtrl_Info[0].B + PowerCtrl_Info[0].Sqrt) / (2 * PowerCtrl_Info[0].A);
					Chassis_Info.Wheel.course[i] = (PowerCtrl_Info[0].Torque[i] / 1.907e-5);
				}
				else
				{
					PowerCtrl_Info[0].Torque[i] = (-PowerCtrl_Info[0].B - PowerCtrl_Info[0].Sqrt) / (2 * PowerCtrl_Info[0].A);
					Chassis_Info.Wheel.course[i] = (PowerCtrl_Info[0].Torque[i] / 1.907e-5);
				}
			}
			else
			{
				if (course_pid_vy[i].Output >= 0)
				{
					PowerCtrl_Info[0].Torque[i] = (-PowerCtrl_Info[0].B) / (2 * PowerCtrl_Info[0].A);
					Chassis_Info.Wheel.course[i] = (PowerCtrl_Info[0].Torque[i] / 1.907e-5);
				}
				else
				{
					PowerCtrl_Info[0].Torque[i] = (-PowerCtrl_Info[0].B) / (2 * PowerCtrl_Info[0].A);
					Chassis_Info.Wheel.course[i] = (PowerCtrl_Info[0].Torque[i] / 1.907e-5);
				}
			}
		}
	}
	else
		for (int i = 0; i < 4; i++)
			Chassis_Info.Wheel.course[i] = course_pid_vy[i].Output;
	if (PowerCtrl_Info[1].Sum.Power_Sum >= PowerCtrl_Info[1].Power_Max)
	{

		for (int i = 0; i < 4; i++)
		{
			PowerCtrl_Info[1].A = PowerCtrl_Info[1].K1;
			PowerCtrl_Info[1].B = PowerCtrl_Info[1].Target.Omiga[i] / 9.55f;
			PowerCtrl_Info[1].C = PowerCtrl_Info[1].Target.Omiga_2[i] * PowerCtrl_Info[1].K2 + PowerCtrl_Info[1].K3 - PowerCtrl_Info[1].Power_Limit[i];
			PowerCtrl_Info[1].Delta = powf(PowerCtrl_Info[1].B, 2.f) - 4 * PowerCtrl_Info[1].A * PowerCtrl_Info[1].C;

			if (isnan(PowerCtrl_Info[1].Delta) == 1 || isinf(PowerCtrl_Info[1].Delta) == 1)
				PowerCtrl_Info[1].Delta = 0;
			if (PowerCtrl_Info[1].Delta >= 0)
			{
				PowerCtrl_Info[1].Sqrt = sqrtf(PowerCtrl_Info[1].Delta);
				if (advance_pid[i].Output >= 0)
				{
					PowerCtrl_Info[1].Torque[i] = (-PowerCtrl_Info[1].B + PowerCtrl_Info[1].Sqrt) / (2 * PowerCtrl_Info[1].A);
					Chassis_Info.Wheel.advance[i] = (PowerCtrl_Info[1].Torque[i] / 1.907e-5);
				}
				else
				{
					PowerCtrl_Info[1].Torque[i] = (-PowerCtrl_Info[1].B - PowerCtrl_Info[1].Sqrt) / (2 * PowerCtrl_Info[1].A);
					Chassis_Info.Wheel.advance[i] = (PowerCtrl_Info[1].Torque[i] / 1.907e-5);
				}
			}
			else
			{
				if (advance_pid[i].Output >= 0)
				{
					PowerCtrl_Info[1].Torque[i] = (-PowerCtrl_Info[1].B) / (2 * PowerCtrl_Info[1].A);
					Chassis_Info.Wheel.advance[i] = (PowerCtrl_Info[1].Torque[i] / 1.907e-5);
				}
				else
				{
					PowerCtrl_Info[1].Torque[i] = (-PowerCtrl_Info[1].B) / (2 * PowerCtrl_Info[1].A);
					Chassis_Info.Wheel.advance[i] = (PowerCtrl_Info[1].Torque[i] / 1.907e-5);
				}
			}
		}
	}
	else
		for (int i = 0; i < 4; i++)
		{
			Chassis_Info.Wheel.advance[i] = advance_pid[i].Output;
		}

	if (Chassis_Info.Power_Max <= 10)

	{
		for (int i = 0; i < 4; i++)
		{
			Chassis_Info.Wheel.advance[i] = 0;
			Chassis_Info.Wheel.course[i] = 0;
		}
	}
}

void Usart_Justfloat_Transmit(float SendValue1, float SendValue2, float SendValue3)
{

	uint8_t Tx_Buf[16];
	uint8_t *SendValue1_Pointer, *SendValue2_Pointer, *SendValue3_Pointer;

	SendValue1_Pointer = (uint8_t *)&SendValue1;
	SendValue2_Pointer = (uint8_t *)&SendValue2;
	SendValue3_Pointer = (uint8_t *)&SendValue3;

	Tx_Buf[0] = *SendValue1_Pointer;
	Tx_Buf[1] = *(SendValue1_Pointer + 1);
	Tx_Buf[2] = *(SendValue1_Pointer + 2);
	Tx_Buf[3] = *(SendValue1_Pointer + 3);
	Tx_Buf[4] = *SendValue2_Pointer;
	Tx_Buf[5] = *(SendValue2_Pointer + 1);
	Tx_Buf[6] = *(SendValue2_Pointer + 2);
	Tx_Buf[7] = *(SendValue2_Pointer + 3);
	Tx_Buf[8] = *SendValue3_Pointer;
	Tx_Buf[9] = *(SendValue3_Pointer + 1);
	Tx_Buf[10] = *(SendValue3_Pointer + 2);
	Tx_Buf[11] = *(SendValue3_Pointer + 3);
	Tx_Buf[12] = 0x00;
	Tx_Buf[13] = 0x00;
	Tx_Buf[14] = 0x80;
	Tx_Buf[15] = 0x7F;
	HAL_UART_Transmit(&huart10, Tx_Buf, sizeof(Tx_Buf), 10);
}
