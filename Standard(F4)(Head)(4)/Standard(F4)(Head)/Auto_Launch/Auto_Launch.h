#ifndef AUTO_LAUNCH_H
#define AUTO_LAUNCH_H

#include "stdint.h"
#include "stdbool.h"
#include "string.h"

typedef struct
{
	float Yaw;
	float Pitch;
	int16_t flag;
	int16_t shoot;
}Auto_Launch_t;


bool Auto_Launch_Init(Auto_Launch_t *Auto);
bool Recv_Auto_Message(Auto_Launch_t *Auto,uint8_t *buf);
#endif