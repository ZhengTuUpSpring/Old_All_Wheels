#include "M2006_Bsp.h"

#define Kp 10.0f
#define Ki 1.0f
#define Kd 0.0f

M2006_Handle_t Driver;

bool M2006_Init(M2006_t *m2006)
{
	if (!m2006)
		return false;
	
	m2006->angle = 0;
	m2006->speed = 0;
	m2006->current = 0;
	m2006->state = 0;
	return true;
}

bool M2006_Handle_Init(M2006_Handle_t *m2006_handle)
{
	if (!m2006_handle)
		return false;
	float pid[5] = {Kp, Ki, Kd, 16384.0f, 16384.0f};
	if (!Pid_Handle_Init(&m2006_handle->pid, pid, Inc_Pid))
	{
		return false;
	}
	return M2006_Init(&m2006_handle->m2006);
}

bool M2006_Data_Resolving(M2006_t *m2006, const uint8_t *CAN_RX_BUF)
{
	if (!m2006 || !CAN_RX_BUF)
		return false;
	m2006->angle = (uint16_t)(CAN_RX_BUF[0] << 8 | CAN_RX_BUF[1]);
	m2006->speed = (int16_t)(CAN_RX_BUF[2] << 8 | CAN_RX_BUF[3]);
	m2006->current = (int16_t)(CAN_RX_BUF[4] << 8 | CAN_RX_BUF[5]);
	m2006->state = CAN_RX_BUF[7];
	return true;
}