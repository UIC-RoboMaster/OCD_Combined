#include "minipc.h"
#include "cmsis_os.h" 
#include "stdio.h"
#include "usbd_cdc_if.h"
//#define MINIPC_SENDLENGTH 16U
//uint8_t MiniPC_SendBuf[MINIPC_SENDLENGTH];
int16_t  SYS=0;
Referee_System_vision_Info_TypeDef Referee_System_vision=
{
.header=0x17,
.ender=0x1A,


};


MiniPc_Receive_Navagation_Typedef Navagation=
{
.header=0xA6,


};

MiniPc_Receive_Auto_aim_Typedef   Auto_aim=
{
.header=0xff,
.ender=0x0d,

};


MiniPc_Send_Auto_aim_Typedef      Auto_aim_Send=
{
.header=0xff,
.ender=0x0d,
.mode=1,
};

float Bit8Tofloat32(uint8_t *Change_Info){
  
	union{
	  float   float32;
		uint8_t Bit8[4];
	
	}Value;

  Value.Bit8[0] = Change_Info[0];
  Value.Bit8[1] = Change_Info[1];
  Value.Bit8[2] = Change_Info[2];
  Value.Bit8[3] = Change_Info[3];

	return Value.float32;
	
}

void MiniPC_Re_navagation(uint8_t* Buf, const uint32_t *Len)
{

  if(Buf[0] == Navagation.header)
  {
		
  Navagation.vx_int[0] = Buf[1];
	Navagation.vx_int[1] = Buf[2];
  Navagation.vx_int[2] = Buf[3];
  Navagation.vx_int[3] = Buf[4];
  Navagation.vx = Bit8Tofloat32( Navagation.vx_int);
  Navagation.vy_int[0] = Buf[5];
	Navagation.vy_int[1] = Buf[6];
  Navagation.vy_int[2] = Buf[7];
  Navagation.vy_int[3] = Buf[8];
  Navagation.vy = Bit8Tofloat32( Navagation.vy_int);
	Navagation.spin_int[0] = Buf[9];
	Navagation.spin_int[1] = Buf[10];
  Navagation.spin_int[2] = Buf[11];
  Navagation.spin_int[3] = Buf[12];
  Navagation.spin = Bit8Tofloat32( Navagation.spin_int);
  if(Navagation.spin==1)
	{
	Navagation.spin_t=1;
	
	
	}
	else
		if(Navagation.spin==0)
		{
		Navagation.spin_t=0;
		
		
		}
	 Navagation.heat_outpost_int[0]=Buf[13];	
	 Navagation.heat_outpost_int[1]=Buf[14];
   Navagation.heat_outpost_int[2]=Buf[15];	
   Navagation.heat_outpost_int[3]=Buf[16];		
Navagation.heat_outpost = Bit8Tofloat32( Navagation.heat_outpost_int);		
  }
	
	
	
}




void MiniPC_Re_Auto_aim(uint8_t* Buf, const uint32_t *Len)
{

	  if(Buf[0] == Auto_aim.header)
  {
		
 
	Auto_aim.fire=Buf[1];
  Auto_aim.Pitch_int[0] = Buf[2];
	Auto_aim.Pitch_int[1] = Buf[3];
  Auto_aim.Pitch_int[2] = Buf[4];
  Auto_aim.Pitch_int[3] = Buf[5];
  Auto_aim.Pitch = Bit8Tofloat32( Auto_aim.Pitch_int);
  Auto_aim.Yaw_int[0] = Buf[6];
	Auto_aim.Yaw_int[1] = Buf[7];
  Auto_aim.Yaw_int[2] = Buf[8];
  Auto_aim.Yaw_int[3] = Buf[9];
  Auto_aim.Yaw = Bit8Tofloat32( Auto_aim.Yaw_int);	
	Auto_aim.distance_int[0]= Buf[10];
	Auto_aim.distance_int[1]= Buf[11];
	Auto_aim.distance_int[2]= Buf[12];
	Auto_aim.distance_int[3]= Buf[13];
	Auto_aim.distance=  Bit8Tofloat32( Auto_aim.distance_int);
//	Navagation.vx_int[0] = Buf[14];
//	Navagation.vx_int[1] = Buf[15];
//  Navagation.vx_int[2] = Buf[16];
//  Navagation.vx_int[3] = Buf[17];
//  Navagation.vx = Bit8Tofloat32( Navagation.vx_int);
//  Navagation.vy_int[0] = Buf[18];
//	Navagation.vy_int[1] = Buf[19];
//  Navagation.vy_int[2] = Buf[20];
//  Navagation.vy_int[3] = Buf[21];
//  Navagation.vy = Bit8Tofloat32( Navagation.vy_int);
		
		
		
		
		
		
		
		
		
	}
}

void MiniPC_Auto_aim_Send(MiniPc_Send_Auto_aim_Typedef*MiniPC_Send)
{

   


}





