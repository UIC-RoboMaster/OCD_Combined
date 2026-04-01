#ifndef MINIPC_H
#define MINIPC_H
#include "cmsis_os.h" 
typedef struct{
uint8_t header;

  float vx;
  float vy;
  float vz;
	float spin;
	float heat_outpost;
	
   uint8_t vx_int[4];
   uint8_t vy_int[4];
	 uint8_t vz_int[4];
	 uint8_t spin_int[4];
	 uint8_t heat_outpost_int[4];
	 uint8_t spin_t;
}MiniPc_Receive_Navagation_Typedef ;

typedef struct{


	 uint8_t header;
	uint8_t fire_accept;
	float Pitch;
	float Yaw;
  float distance;
  uint8_t reserved;	
	uint8_t ender;
   uint8_t Yaw_int[4];
   uint8_t Pitch_int[4];
   uint8_t fire;
	uint8_t distance_int[4];
}MiniPc_Receive_Auto_aim_Typedef ;


typedef struct{


uint8_t header;
uint8_t mode;
float roll;
float pitch;
float yaw;
uint8_t reserved;
uint8_t ender;


}MiniPc_Send_Auto_aim_Typedef ;


typedef struct
{
uint8_t header;	
	
	
uint8_t supply_zone;
uint8_t buff_status;
	
uint16_t red_7_robot_hp;
uint16_t blue_7_robot_hp;	
	
uint8_t game_type;
uint8_t game_prograss;
int16_t stage_temain_time;
	
uint8_t NOT_DETECTED ;
uint8_t DETECTED ;
uint8_t friendly_supply_zone_non_exchange;
uint8_t center_gain_point;
	
int16_t current_hp;
uint16_t maxium_hp;
	
float robot_pos_x;
float robot_pos_y;
float robot_pos_angle;	

int16_t outpost_HP;

uint8_t remaining_power;
uint8_t Low;

uint8_t ender;	
uint16_t projectile_allowance_17mm;

uint8_t hurt;

}Referee_System_vision_Info_TypeDef;





extern Referee_System_vision_Info_TypeDef Referee_System_vision;
extern MiniPc_Send_Auto_aim_Typedef      Auto_aim_Send;
extern MiniPc_Receive_Navagation_Typedef Navagation;
extern MiniPc_Receive_Auto_aim_Typedef   Auto_aim;
extern void MiniPC_Auto_aim_Send(MiniPc_Send_Auto_aim_Typedef*MiniPC_Send);
extern void MiniPC_Re_Auto_aim(uint8_t* Buf, const uint32_t *Len);
extern void MiniPC_Re_navagation(uint8_t* Buf, const uint32_t *Len);

#endif