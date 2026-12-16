#ifndef M3508Handler_H
#define M3508Handler_H

#include "BspM3508.h"
#include "stdbool.h"

//#define Power_Meter  //功率计模式
#define POWER_Limit  
#define POWER_Control//功率闭环模式

#define Wheel_Speed_Scale_Factor 6.0f

bool Chassis_Init(M3508_SinRing_t *wheel);
int16_t Get_Chassis_Wmag(M3508_SinRing_t *wheel);
bool Chassis_Control(M3508_SinRing_t *wheel, float x_mag, float y_mag, float w_mag,
                     bool mode, uint8_t rc_sw, bool key_sw, float angle);

#endif