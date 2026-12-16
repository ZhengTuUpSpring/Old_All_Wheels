#ifndef M3508Handler_H
#define M3508Handler_H

#include "BspM3508.h"
#include "stdbool.h"
#include "M2006_Bsp.h"

#define Power_Meter
#define POWER_Limit
//#define POWER_Control

#define Wheel_Speed_Scale_Factor 3.0f

bool Trigger_Init(M3508_SinRing_t *trigger);
bool Launch_Control(M3508_SinRing_t *trigger, M2006_Handle_t *driver, bool trig_flag, bool drv_flag);

#endif