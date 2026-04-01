#include "Comm_Task.h"
#include "cmsis_os.h"


Comm_Iifo_Typedef Comm_Info;



static void Comm(void );
	


 void Comm_Task(void const * argument)
{
  /* USER CODE BEGIN Comm_Task */
  /* Infinite loop */
	Comm_Info.StdId=0x100;
  for(;;)
  {
	  
	  Comm();
    osDelay(1);
  }
  /* USER CODE END Comm_Task */
}




void Comm(void )
	
{
	
	
	if(remote_ctrl.rc.s[1]==2||remote_ctrl.rc_lost==1)
		Comm_Info.mode=Disable;
	else if (remote_ctrl.rc.s[1]==3)
	{
	if (remote_ctrl.rc.s[0]==1)
		Comm_Info.mode=Spin;
	else Comm_Info.mode=Follow;
	}
	else if(remote_ctrl.rc.s[1]==1)
    Comm_Info.mode=Lock;
	
	
	Comm_Info.Move.Vx =remote_ctrl.rc.ch[2];
	Comm_Info.Move.Vy=remote_ctrl.rc.ch[3];

	
	
	Comm_Info.Output [0]=(int16_t)(Comm_Info.mode<<8)|(int16_t)(Comm_Info.power);
		
	Comm_Info.Output[1]=Comm_Info.Move.Vx;
	Comm_Info.Output[2]=Comm_Info.Move.Vy;
	
     
}

