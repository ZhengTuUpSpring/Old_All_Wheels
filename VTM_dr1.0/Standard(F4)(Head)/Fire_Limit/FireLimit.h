#ifndef FIRE_LIMIT_H
#define FIRE_LIMIT_H

#include "stdint.h"
#include "stdbool.h"

typedef struct
{
	// 热量限制
	uint16_t Q_current;
	uint16_t Q_next;
	uint16_t Q_limit;
	uint16_t cooldown;
	
	bool q_flag;
	
	// 转速限制
	float initial_speed;
	float speed_limit;
	
	bool v_flag;

	
}Fire_Limit_t;

bool Fire_limit_Init(Fire_Limit_t *fire_ctrl);
bool Recv_FireLimit_Message(Fire_Limit_t *fire_ctrl,uint8_t *buf);
bool FireLimit_Control(Fire_Limit_t *fire_ctrl, uint8_t policy);
#endif