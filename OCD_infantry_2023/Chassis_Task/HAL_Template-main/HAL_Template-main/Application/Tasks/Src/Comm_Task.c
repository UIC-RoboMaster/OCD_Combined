#include "cmsis_os.h"
#include "Comm_Task.h"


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

			Comm_Info.mode=(uint8_t)(Comm_Info.Input[0]>>8);
			Comm_Info.power=(uint8_t)(Comm_Info.Input[0]);
			Comm_Info.Move.Vx=Comm_Info.Input[1];
			Comm_Info.Move.Vy=Comm_Info.Input[2];


}
