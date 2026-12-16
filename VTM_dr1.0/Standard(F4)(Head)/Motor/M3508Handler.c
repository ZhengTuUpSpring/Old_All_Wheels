#include "M3508Handler.h"
#include "MyTaskHandler.h"
#include "usart.h"
#include "math.h"
#include "stdlib.h"
#include "string.h"

#define SQRT2_OVER_2 0.70710678118
#define OuterRing_Repeat_Time 15

#define Tkp 50.0f
#define Tki 3.0f
#define Tkd 0.0f

#define Driver_Speed 6000
#define TRIGGER_SPEED 6000

M3508_SinRing_t Trigger[2];
extern M2006_Handle_t Driver;

int fireflag = 0;
int flag11 = 0;
int Blocking = 0;

bool Trigger_Init(M3508_SinRing_t *trigger)
{
	if (trigger == NULL)
		return false;
	float pid[5] = {Tkp, Tki, Tkd, 16384.0f, 16384.0f};
	for (uint8_t i = 0; i < 2; i++)
	{
		if (!M3508_SinRing_Init(&trigger[i], pid, Inc_Pid))
		{
			return false;
		}
	}
	return true;
}

bool Launch_Control(M3508_SinRing_t *trigger, M2006_Handle_t *driver, bool trig_flag, bool drv_flag)
{
	if (trigger == NULL || driver == NULL)
		return false;

	uint8_t txbuf[8] = {0};
	int16_t txdata[4] = {0};

	if (trig_flag == 1)
	{
		txdata[0] = (int16_t)PID_Calculate(&trigger[0].pid, trigger[0].m3508.Velocity, TRIGGER_SPEED);
		txdata[1] = (int16_t)PID_Calculate(&trigger[1].pid, trigger[1].m3508.Velocity, -TRIGGER_SPEED);
	}
	else if (trig_flag == 0)
	{
		txdata[0] = (int16_t)PID_Calculate(&trigger[0].pid, trigger[0].m3508.Velocity, 0);
		txdata[1] = (int16_t)PID_Calculate(&trigger[1].pid, trigger[1].m3508.Velocity, 0);
	}

	if (drv_flag == 1 && trig_flag == 1)
	{
		txdata[2] = (int16_t)PID_Calculate(&driver->pid, driver->m2006.speed, -Driver_Speed);
		if (Driver.m2006.speed == 0)
		{
			flag11 = 1;
			Blocking += 1;
		}
		if (flag11 == 1)
		{
			fireflag++;
			if (fireflag > 30)
			{
				txdata[2] = (int16_t)PID_Calculate(&driver->pid, driver->m2006.speed, Driver_Speed);
			}
			if (fireflag > 50)
			{
				fireflag = 0;
				flag11 = 0;
				txdata[2] = 0;
			}
		}
	}
	else
	{
		/* 关拨弹或摩擦轮未开启时：清零拨弹盘 Inc_Pid 内部状态与卡弹计数，直接发 0 电流，
		   彻底杜绝 Inc_Pid 切停反向打满/锁死在 +16384 及无摩擦轮时闷弹 */
		driver->pid.Err[0] = 0.0f;
		driver->pid.Err[1] = 0.0f;
		driver->pid.Err[2] = 0.0f;
		driver->pid.Pout   = 0.0f;
		driver->pid.Iout   = 0.0f;
		driver->pid.Dout   = 0.0f;
		driver->pid.Tout   = 0.0f;
		fireflag = 0;
		flag11   = 0;
		txdata[2] = 0;
	}

	txbuf[0] = txdata[0] >> 8 & 0xFF;
	txbuf[1] = txdata[0] & 0xFF;
	txbuf[2] = txdata[1] >> 8 & 0xFF;
	txbuf[3] = txdata[1] & 0xFF;
	txbuf[4] = txdata[2] >> 8 & 0xFF;
	txbuf[5] = txdata[2] & 0xFF;

	if (SendLaunchInstruction(txbuf) == CAN1_TxOK)
	{
		return true;
	}
	else
		return false;
}