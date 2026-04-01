#ifndef COMM_TASK_H
#define COMM_TASK_H

#include "remote_control.h"

typedef enum
	
{
	Disable,//Ê§ÄÜ
	Follow,//¸úËæ
	Spin,//Ð¡ÍÓÂÝ
	Lock,//Ëø¶¨
	
}Comm_Mode_Name;

			typedef struct 
			{
				
			char  mode;
			char power;
			struct {
				    float Vy;
				    float Vx;
					}Move;
			int16_t Output[4];
		    uint32_t StdId;
			
			}Comm_Iifo_Typedef;
			
			extern Comm_Iifo_Typedef Comm_Info;

#endif

