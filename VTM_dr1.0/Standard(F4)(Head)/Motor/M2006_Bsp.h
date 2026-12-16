#ifndef M2006_BSP_H
#define M2006_BSP_H

#include "stdint.h"
#include "stdbool.h"
#include "PID.h"

typedef struct
{
	uint16_t angle;
	int16_t speed;
	int16_t current;
	uint8_t state;
} M2006_t;

typedef struct
{
	M2006_t m2006;
	Pid_t pid;
} M2006_Handle_t;

bool M2006_Handle_Init(M2006_Handle_t *m2006_handle);
bool M2006_Data_Resolving(M2006_t *m2006, const uint8_t *CAN_RX_BUF);

#endif