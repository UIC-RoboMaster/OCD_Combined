#ifndef MINIPC_H
#define MINIPC_H
#include "cmsis_os.h" 
typedef struct{
uint8_t header;

  float vx;
  float vy;
  float vz;






}MiniPc_Receive_Navagation_Typedef ;

typedef struct{


	 uint8_t header;
	uint8_t fire_accept;
	float pitch;
	float yaw;
  float distance;
  uint8_t reserved;	
	uint8_t ender;


}MiniPc_Receive_Auto_aim_Typedef ;

extern MiniPc_Receive_Navagation_Typedef Navagation;
extern MiniPc_Receive_Auto_aim_Typedef   Auto_aim;





#endif