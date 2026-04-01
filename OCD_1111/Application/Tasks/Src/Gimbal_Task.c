#include "Gimbal_Task.h"
#include "cmsis_os.h"
#include "pid.h"
#include  "remote_control.h"
#include "INS_Task.h"
#include "System_Task.h"
#include "Vision_Task.h"
#include "Motor.h"
#include "api_trajectory.h"
//#include "config.h"

//#include "Shoot_Task.h"

Gimbal_Info_Typedef Gimbal_Info;
PID_Info_TypeDef Gimbal_Pid[12];

bool Flag_E;
int x_i;
int Gimbal_GetTick;float  Gimbal_tim;


float
Pitch_Angle_Max= 33.f,
Pitch_Angle_Min= -13.f,


/*------------------------pid数据填充 ----------------------------------------------*/	

Gimbal_Pid_Para[][6] = {     
    [Yaw_Angle] =    {20,   0.005,   0, 0, 2000, 12000},       
    [Yaw_Speed] =    {250,   0.01,   0, 0, 2000, 27000},              
    [Pitch_Angle] =  {40,  0.01f,   0, 0, 20, 5000},             
    [Pitch_Speed] =  {55, 0.01,   0, 0, 20, 15000},
	
	[Lock_Yaw_Angle] =    {500,   0.0f,   0, 0,    2000,   20000},       
    [Lock_Yaw_Speed] =    {25,    0,       0, 0, 	2000,   30000},              
    [Lock_Pitch_Angle] =  {16 ,   0.f,     0, 0,    20  , 	  500},             
    [Lock_Pitch_Speed] =  {90 ,   0   ,    0, 0,    20  ,	 8000},
	
	[Auto_Yaw_Angle]   =  {100,   0.08f,   1.2, 0, 2000, 10000},
	[Auto_Yaw_Speed]   =  {120,   0.03f,   0.6, 0, 2000, 27000},
	
	[Magnifier_Angle]  =  {45,   0.f,   0, 0, 2000, 10000},
	[Magnifier_Speed]  =  {20,   0.f,   0, 0, 2000, 10000},

};
//Gimbal_Info.Limit.max=0;

static void Gimbal_Pid_Init(void);
static void Solve(void);
static void Gimbal_ON(void );
static void Gimbal_OFF(void );
//static void Gimbal_TX(void);    
static void Limit_Angle(float *Input,float Max,float Min);


void Gimbal_Task(void const * argument)
{
  /* USER CODE BEGIN Gimbal_Task */
	Gimbal_Pid_Init();
	TickType_t systick = 0;
	systick = osKernelSysTick();

  /* Infinite loop */
  for(;;)
  {
		if((Gimbal_Info.Mode==OFF)&&Gimbal_Info.Last_Mode==OFF)//云台模式判断   选择执行
		{
			Gimbal_OFF();
		}
		else 
		{
			Solve();
			Gimbal_ON();

		}
		Gimbal_Info.Last_Mode_2=Gimbal_Info.Last_Mode;
		Gimbal_Info.Last_Mode=Gimbal_Info.Mode;
//		if(remote_ctrl.rc.s[1]==2&&remote_ctrl.rc.s[0]==3)
//	    {
//		Solve();
//		Gimbal_ON();
//		}
//		Gimbal_TX();
		
				Gimbal_tim=1000.f/(HAL_GetTick()-Gimbal_GetTick);
		Gimbal_GetTick=HAL_GetTick();

    osDelayUntil(&systick,1);
  }
  /* USER CODE END Gimbal_Task */
}



void Gimbal_Pid_Init(void)//pid数据初始化
{
			PID_Init(&Gimbal_Pid[Yaw_Angle ],        PID_POSITION,   Gimbal_Pid_Para[Yaw_Angle]);  
			PID_Init(&Gimbal_Pid[Yaw_Speed ],	     PID_POSITION,   Gimbal_Pid_Para[Yaw_Speed]);  
			PID_Init(&Gimbal_Pid[Pitch_Angle ],      PID_POSITION,   Gimbal_Pid_Para[Pitch_Angle]);  
			PID_Init(&Gimbal_Pid[Pitch_Speed ],      PID_POSITION,   Gimbal_Pid_Para[Pitch_Speed]);  
			PID_Init(&Gimbal_Pid[Lock_Yaw_Angle ], 	 PID_POSITION,   Gimbal_Pid_Para[Lock_Yaw_Angle]);  
			PID_Init(&Gimbal_Pid[Lock_Yaw_Speed ],   PID_POSITION,   Gimbal_Pid_Para[Lock_Yaw_Speed]);  
			PID_Init(&Gimbal_Pid[Lock_Pitch_Angle ], PID_POSITION,   Gimbal_Pid_Para[Lock_Pitch_Angle]);  
			PID_Init(&Gimbal_Pid[Lock_Pitch_Speed ], PID_POSITION,   Gimbal_Pid_Para[Lock_Pitch_Speed]); 
	
			PID_Init(&Gimbal_Pid[8], PID_POSITION,   Gimbal_Pid_Para[Auto_Yaw_Angle]);  
			PID_Init(&Gimbal_Pid[9], PID_POSITION,   Gimbal_Pid_Para[Auto_Yaw_Speed]); 
	
			PID_Init(&Gimbal_Pid[10], PID_POSITION,   Gimbal_Pid_Para[Magnifier_Angle]);  
			PID_Init(&Gimbal_Pid[11], PID_POSITION,   Gimbal_Pid_Para[Magnifier_Speed]);  
	
	/*------------------------两个前馈的数据   由于pid参数不同故参数也不同----------------------------------------*/	

			Gimbal_Info.Feedforward.P[0]=30;
			Gimbal_Info.Feedforward.P[1]=17;
	/*------------------------初始时云台的角度   英雄断电时为低头状态  初始值为0要猛抬头  所以下调为-5----------------------------------------------*/	

			Gimbal_Info.Target.Pitch_Angle=-5;
			Gimbal_Info.Restart.Buffer_Time=0.8f;//云台重新上电后的使能延时大小 达妙上电后自检需要时间  此时使能不可用
	
	/*------------------------倍镜相关内容的初始化----------------------------------------------*/	

			Gimbal_Info.Magnifier.Current=6000;//校准的电流值大小
			Gimbal_Info.Magnifier.State=CALIBRATION;//倍镜初始状态为校准
	
//	Vision_Info.Bias_Yaw=0.;
//	Vision_Info.Bias_Pitch=-1.5;
}

void Limit_Angle(float *Input,float Max,float Min)
{
	if((*Input) <(Min))
	{(*Input)=(Min);}
	else if((*Input)>(Max))
	{(*Input)=(Max);}
}



void Solve(void)
	{
		
		
		
//	if(MOUSE_PRESSED_RIGHT&&Flag.press_r)
//	{
//		if(Gimbal_Info.Mode==ON)
//		Gimbal_Info.Mode=AUTO;
//		else Gimbal_Info.Mode=ON;
//		Flag.press_r=0;
//	}
//	else if(!Flag.press_r)
//		Flag.press_r=1;

	
	
			if((Gimbal_Info.Mode==AUTO)&&(Vision_Info.target_Yaw))//自瞄开启且识别到目标装甲板
				{
						if((fabs(MiniPC_ReceivePacket.v_yaw)>=2.0f)||(MiniPC_ReceivePacket.id==0))
						Gimbal_Info.Target.Yaw_Angle=SolveTrajectory.Center_Lock_Yaw*RadiansToDegrees;
						else
						Gimbal_Info.Target.Yaw_Angle=Vision_Info.target_Yaw;
						
						Gimbal_Info.Target.Pitch_Angle=Vision_Info.target_Pitch;//+Vision_Info.Bias_Pitch;

						
					
					
	//						Gimbal_Info.Target.Yaw_Angle-=remote_ctrl.rc.ch[0]*0.00002f;
	//						Gimbal_Info.Target.Pitch_Angle-=remote_ctrl.rc.ch[1]*0.00002f;
				}
				
			else if(Gimbal_Info.Magnifier.State==OPEN)//倍镜打开时  为方便修正弹道调整了鼠标的响应速度
				{
													
					Gimbal_Info.Target.Yaw_Angle-=remote_ctrl.rc.ch[0]*0.0001f*pow(fabsf(remote_ctrl.rc.ch[0]/440.f),2.f)
					+remote_ctrl.mouse.x*0.0005f;//+Vision_Info.target_Yaw;
					Gimbal_Info.Target.Pitch_Angle+=remote_ctrl.rc.ch[1]*0.00008f*pow(fabsf(remote_ctrl.rc.ch[1]/440.f),2.f)
					-remote_ctrl.mouse.y*0.0004f;//+Vision_Info.target_Pitch;
				}
			else //一般情况下的目标值
				{
					Gimbal_Info.Target.Yaw_Angle-=remote_ctrl.rc.ch[0]*0.0001f*pow(fabsf(remote_ctrl.rc.ch[0]/440.f),2.f)
					+remote_ctrl.mouse.x*0.001f;//+Vision_Info.target_Yaw;
					Gimbal_Info.Target.Pitch_Angle+=remote_ctrl.rc.ch[1]*0.00008f*pow(fabsf(remote_ctrl.rc.ch[1]/440.f),2.f)
					-remote_ctrl.mouse.y*0.0008f;//+Vision_Info.target_Pitch;
								
				}
				
				if(KeyBoard_E&&Flag.E)
				{
					Gimbal_Info.Target.Yaw_Angle-=90;
					Flag.E=0;
				}
				else if(!KeyBoard_E)
					Flag.E=1;				
				if(KeyBoard_Q&&Flag.Q)
				{
					Gimbal_Info.Target.Yaw_Angle+=90;
					Flag.Q=0;
				}
				else if(!KeyBoard_Q)
					Flag.Q=1;

				if(Comm_Info.Gimbal.survive&&(Gimbal_Info.Mode))//云台角度限幅   避免云台碰到机械限位引起堵转  达妙堵转分分钟报红罢工
				{
					if(GIMBAL_PITCH_Motor[PITCH].Data.angle>=131.6f)
						Gimbal_Info.Target.Pitch_Angle-=0.1f;
					else if(GIMBAL_PITCH_Motor[PITCH].Data.angle<=84.6f)
						Gimbal_Info.Target.Pitch_Angle+=0.1f;
				}		
			
			for(;Gimbal_Info.Target.Yaw_Angle-INS_Info.yaw_tolangle>=360;)//处理目标值和当前值  避免目标值和当前值偏差过大引起云台疯转（当你在场上死亡后复活  云台直接开启爱的魔力转圈圈   你就想吧  有多快乐）
				Gimbal_Info.Target.Yaw_Angle-=360;
			for(;Gimbal_Info.Target.Yaw_Angle-INS_Info.yaw_tolangle<=-360;)
				Gimbal_Info.Target.Yaw_Angle+=360;
				
			if(Gimbal_Info.Target.Yaw_Angle-INS_Info.yaw_tolangle>180)//差不多同上  处理目标角度问题
			     Gimbal_Info.Target.Yaw_Angle-=360;
			else if(Gimbal_Info.Target.Yaw_Angle-INS_Info.yaw_tolangle<-180)
				 Gimbal_Info.Target.Yaw_Angle+=360;


}

void Gimbal_ON(void )
{
	/*------------------------前馈值计算----------------------------------------------*/	

	Gimbal_Info.Feedforward.Output[0]=Comm_Info.Gimbal.Feedforward*Gimbal_Info.Feedforward.P[0]/100.f;
	Gimbal_Info.Feedforward.Output[1]=Comm_Info.Gimbal.Feedforward*Gimbal_Info.Feedforward.P[1]/100.f;
	
	if(   //一堆判断  当条件满足时执行云台锁定   
		(Comm_Info.Chassis.Mode==Lock)&&(Gimbal_Info.Mode!=AUTO)
		&&(!MOUSE_X_MOVE_SPEED)&&(!MOUSE_Y_MOVE_SPEED)
		&&(!remote_ctrl.rc.ch[0])&&(!remote_ctrl.rc.ch[1])
		&&(!Comm_Info.Chassis.Move.Vx)&&(!Comm_Info.Chassis.Move.Vy)
	  )
	{
		
						Gimbal_Info.Lock_Change++;//有延时 0.3秒如果还满足条件那就编码器锁定云台  因为懒所有最后p轴也没写编码器锁定
						if(Gimbal_Info.Lock_Change>=300)
						{
						f_PID_Calculate(&Gimbal_Pid[4],Gimbal_Info.Target.Luck_Yaw_Angle,GIMBAL_YAW_Motor[YAW].Data.angle);			//YAW
						Gimbal_Info.Yaw_Output[YAW]=f_PID_Calculate(&Gimbal_Pid[5],Gimbal_Pid[4].Output ,INS_Info.yaw_gyro);
							
						f_PID_Calculate(&Gimbal_Pid[2],Gimbal_Info.Target.Pitch_Angle ,INS_Info.rol_angle);			//PITCH
						Gimbal_Info.Pitch_Output[PITCH]= f_PID_Calculate(&Gimbal_Pid[3],Gimbal_Pid[2].Output ,INS_Info.rol_gyro);
							
							
//						f_PID_Calculate(&Gimbal_Pid[6],Gimbal_Info.Target.Luck_Pitch_Angle ,GIMBAL_PITCH_Motor[PITCH].Data.angle);			//PITCH
//						Gimbal_Info.Pitch_Output[PITCH]= f_PID_Calculate(&Gimbal_Pid[7],Gimbal_Pid[6].Output,GIMBAL_PITCH_Motor[PITCH].Data.velocity);
						Gimbal_Info.Target.Yaw_Angle=INS_Info.yaw_tolangle;
//						Gimbal_Info.Target.Pitch_Angle=INS_Info.rol_angle;		

						}
						else
						{
						f_PID_Calculate(&Gimbal_Pid[0],Gimbal_Info.Target.Yaw_Angle,INS_Info.yaw_tolangle);			//YAW
						Gimbal_Info.Yaw_Output[YAW]= f_PID_Calculate(&Gimbal_Pid[1],Gimbal_Pid[0].Output-Gimbal_Info.Feedforward.Output[1] ,INS_Info.yaw_gyro);
						f_PID_Calculate(&Gimbal_Pid[2],Gimbal_Info.Target.Pitch_Angle ,INS_Info.rol_angle);			//PITCH
						Gimbal_Info.Pitch_Output[PITCH]= f_PID_Calculate(&Gimbal_Pid[3],Gimbal_Pid[2].Output ,INS_Info.rol_gyro);
						
						Gimbal_Info.Target.Luck_Yaw_Angle  = GIMBAL_YAW_Motor[YAW].Data.angle;
//						Gimbal_Info.Target.Luck_Pitch_Angle  = GIMBAL_PITCH_Motor[PITCH].Data.angle+0.9f;
						
						};
						
		

		
		
//						Gimbal_Info.Target.Yaw_Angle=INS_Info.yaw_tolangle;
//						Gimbal_Info.Target.Pitch_Angle=INS_Info.rol_angle;		

						

	}
	else if((Gimbal_Info.Mode==AUTO)&&(Vision_Info.target_Yaw))//自瞄开启且有目标时  
	{
						f_PID_Calculate(&Gimbal_Pid[8],Gimbal_Info.Target.Yaw_Angle,INS_Info.yaw_tolangle);			//YAW
						Gimbal_Info.Yaw_Output[YAW]= f_PID_Calculate(&Gimbal_Pid[9],Gimbal_Pid[8].Output-Gimbal_Info.Feedforward.Output[0] ,INS_Info.yaw_gyro);
						f_PID_Calculate(&Gimbal_Pid[2],Gimbal_Info.Target.Pitch_Angle ,INS_Info.rol_angle);			//PITCH
						Gimbal_Info.Pitch_Output[PITCH]= f_PID_Calculate(&Gimbal_Pid[3],Gimbal_Pid[2].Output ,INS_Info.rol_gyro);
						Gimbal_Info.Lock_Change=0;
	
	
	
	}
	else 
	{
						f_PID_Calculate(&Gimbal_Pid[0],Gimbal_Info.Target.Yaw_Angle,INS_Info.yaw_tolangle);			//YAW
						Gimbal_Info.Yaw_Output[YAW]= f_PID_Calculate(&Gimbal_Pid[1],Gimbal_Pid[0].Output -Gimbal_Info.Feedforward.Output[1],INS_Info.yaw_gyro);
						f_PID_Calculate(&Gimbal_Pid[2],Gimbal_Info.Target.Pitch_Angle ,INS_Info.rol_angle);			//PITCH
						Gimbal_Info.Pitch_Output[PITCH]= f_PID_Calculate(&Gimbal_Pid[3],Gimbal_Pid[2].Output ,INS_Info.rol_gyro);
						Gimbal_Info.Lock_Change=0;
	}
	 
	
	 
	DM_MIT_Torque_Ctrl(Gimbal_Info.Pitch_TX,Gimbal_Info.Pitch_Output[1]);//后加的函数   处理达妙电机发送数据的
	
	/*------------------------当云台从失能转为使能时  发送使能帧---------------------------------------------*/	

	if(Gimbal_Info.Last_Mode==OFF)
	DM_Start(Gimbal_Info.Pitch_TX);
//	Gimbal_Info.Mode=ON;	
	
	
	if(!Comm_Info.Gimbal.survive)//裁判系统给云台断电时  执行以下内容
	{
	Gimbal_Info.Restart.Dead_Time=HAL_GetTick()*1e-3;
	Gimbal_Info.Restart.State=1;
	Gimbal_Info.Target.Yaw_Angle=INS_Info.yaw_tolangle;
	Gimbal_Info.Target.Pitch_Angle=5.f;
	}
	else if((HAL_GetTick()*1e-3-Gimbal_Info.Restart.Dead_Time>=Gimbal_Info.Restart.Buffer_Time)&&(Gimbal_Info.Restart.State))//云台从断电切换到有电状态  且大于延时时间
	{
		DM_Start(Gimbal_Info.Pitch_TX);
		Gimbal_Info.Restart.State=0;
		//Gimbal_Info.Target.Yaw_Angle=INS_Info.yaw_tolangle;
		Gimbal_Info.Target.Pitch_Angle=5.f;

		
	}
	
	if(Comm_Info.Gimbal.survive&&(fabs(Gimbal_Info.Target.Pitch_Angle-INS_Info.rol_angle)>=3))//又双叒叕一层保护  避免达妙使能失败引起没有p轴的尴尬处境
	{Gimbal_Info.Restart.Cycle++;
		if(Gimbal_Info.Restart.Cycle>=1000){
		DM_Start(Gimbal_Info.Pitch_TX);
		Gimbal_Info.Restart.Cycle=0;
		}
	}
	
//	else if(fabs(Gimbal_Info.Target.Pitch_Angle-INS_Info.rol_angle)<=3)
//	Gimbal_Info.Cycle=0;
	
/*------------------------倍镜----------------------------------------------*/	
	if(Gimbal_Info.Magnifier.State==CALIBRATION)//上电自动校准
	{
		Gimbal_Info.Magnifier.Target+=0.01f;
//		Gimbal_Info.Magnifier.Target=Gimbal_Info.Magnifier.Start;
		if(GIMBAL_YAW_Motor[2].Data.current>=Gimbal_Info.Magnifier.Current)
		{
		Gimbal_Info.Magnifier.Zero=GIMBAL_YAW_Motor[2].Data.angle;
		Gimbal_Info.Magnifier.Close_Angle=Gimbal_Info.Magnifier.Zero-4;
		Gimbal_Info.Magnifier.Open_Angle=Gimbal_Info.Magnifier.Zero-69.30131529;
		Gimbal_Info.Magnifier.State=CLOSE;
		}
	}
	
	if((Comm_Info.Chassis.Mode!=Lock)&&(Gimbal_Info.Magnifier.State!=CALIBRATION))//底盘非锁定状态时倍镜不可打开  方便“超电一开  溜溜球”跑路		
		Gimbal_Info.Magnifier.State=CLOSE;
	
	else if((Comm_Info.Chassis.Mode==Lock)&&(Gimbal_Info.Magnifier.State!=CALIBRATION))//底盘在锁定状态且校准完毕
	{
		if(KeyBoard_R &&Flag.R)
		{
			if(Gimbal_Info.Magnifier.State==CLOSE)
			Gimbal_Info.Magnifier.State=OPEN;
			else Gimbal_Info.Magnifier.State=CLOSE;
			Flag.R=0;
		}
		else if(!KeyBoard_R)
		{
			Flag.R=1;
		}

		if(KeyBoard_R && Gimbal_Info.Magnifier.State==OPEN)
		{
			Gimbal_Info.Magnifier.Open_Angle+=MOUSE_Z_MOVE_SPEED *0.002;
		}
	}
		
		if(Gimbal_Info.Magnifier.State==CLOSE)
			Gimbal_Info.Magnifier.Target=Gimbal_Info.Magnifier.Close_Angle;
		else if(Gimbal_Info.Magnifier.State==OPEN)
			Gimbal_Info.Magnifier.Target=Gimbal_Info.Magnifier.Open_Angle;
		
		f_PID_Calculate(&Gimbal_Pid[10],Gimbal_Info.Magnifier.Target,GIMBAL_YAW_Motor[MAGNIFIER].Data.angle);			
		Gimbal_Info.Yaw_Output[MAGNIFIER]=f_PID_Calculate(&Gimbal_Pid[11],Gimbal_Pid[10].Output ,GIMBAL_YAW_Motor[MAGNIFIER].Data.velocity);
	
}
void Gimbal_OFF(void )
{			/*------------------------云台卸力状态下刷新当前值为目标值  避免一使能云台突然旋转撞到什么东西-------------------------------------------*/	

						Gimbal_Info.Target.Yaw_Angle=INS_Info.yaw_tolangle;
						Gimbal_Info.Target.Pitch_Angle=INS_Info.rol_angle;

						Gimbal_Info.Yaw_Output[YAW]=0;
						Gimbal_Info.Yaw_Output[MAGNIFIER]=0;
						Gimbal_Info.Pitch_Output[PITCH]=0;
	
	DM_MIT_Torque_Ctrl(Gimbal_Info.Pitch_TX,Gimbal_Info.Pitch_Output[1]);
	
	
	
    if(Gimbal_Info.Last_Mode_2!=OFF)//判断并发送失能帧
	{
	DM_Lock(Gimbal_Info.Pitch_TX);
	Gimbal_Info.Restart.Cycle=0;
	}
	


	if(GIMBAL_PITCH_Motor[PITCH].Data.error!=0)//达妙报警后   清除故障码   使其进入可用状态
	{
	Gimbal_Info.Restart.Cycle++;
		if(Gimbal_Info.Restart.Cycle>=4000)
		{
		DM_Reset(Gimbal_Info.Pitch_TX);
		Gimbal_Info.Restart.Cycle=0;
		}
	
	
	}

}
