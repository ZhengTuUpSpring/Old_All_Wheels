#include "FireLimit.h"

bool Fire_limit_Init(Fire_Limit_t *fire_ctrl)
{
	if(!fire_ctrl) return false;
	fire_ctrl->Q_current = 0;
	fire_ctrl->Q_next = 0;
	fire_ctrl->Q_limit = 0;
	fire_ctrl->q_flag = false;
	
	return true;
}

bool Recv_FireLimit_Message(Fire_Limit_t *fire_ctrl,uint8_t *buf)
{
	if(!fire_ctrl || !buf) return false;
	fire_ctrl->Q_current =  (uint16_t)(buf[0] << 8 | buf[1]);
	fire_ctrl->Q_limit   =  (uint16_t)(buf[2] << 8 | buf[3]);
	fire_ctrl->cooldown  =  (uint16_t)(buf[4] << 8 | buf[5]);
	return true;
}

bool FireLimit_Control(Fire_Limit_t *fire_ctrl, uint8_t policy)
{
	if(!fire_ctrl) return false;
	
	switch(policy)
	{
		case 0:
        {
			fire_ctrl->q_flag = fire_ctrl->Q_current >= fire_ctrl->Q_limit*0.8 ?  true : false;
		}break;
		case 1:
        {
			uint8_t n = 1;
			float dt = 0.002;
			fire_ctrl->Q_next = fire_ctrl->Q_current + 10*n - fire_ctrl->cooldown * dt;
			fire_ctrl->q_flag = fire_ctrl->Q_next > fire_ctrl->Q_limit ?  true : false;
		}break;
	}
	
	fire_ctrl->q_flag = fire_ctrl->Q_limit == 0 ? false : fire_ctrl->q_flag;
	return true;
}