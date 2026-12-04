#include "GM6020_Handler.h"
#include "VTM03_Handler.h"
#define IKP 48.0f
#define IKI 0.002f
#define IKD 4.0f

#define EKP 91.0f
#define EKI 4.0f
#define EKD 8.0f

#define MaxPitchAngle 225.0f
#define MinPitchAngle 190.0f

extern VTM_Handle_t VTM;

static inline float Limit_Angle(float angle)
{
	if (angle > MaxPitchAngle)
		return MaxPitchAngle;
	else if (angle < MinPitchAngle)
		return MinPitchAngle;
	else
		return angle;
}

bool Pitch_Init(gm6020_handle_t *gm6020)
{
	if (gm6020 == NULL)
		return false;
	
	float ipid[5] = {IKP, IKI, IKD, 11000.0f, 110000.0f};
	float epid[5] = {EKP, EKI, EKD, 200.0f, 200.0f};
	return GM6020_Init(gm6020, ipid, epid, Pos_Pid, Pos_Pid);
}

bool Pitch_Control(gm6020_handle_t *gm6020, int16_t speed, float angle_diff, bool auto_flag)
{
	if (gm6020 == NULL)
		return false;

	static float vel = 0.0f;
	static float angle = 212.0f;

	if (gm6020->repet == OutRingRepetTime)
	{
		if (auto_flag == 1)
		{
			angle = angle_diff + gm6020->gm6020.angle;
		}
		else
		{
			angle += speed / 2300.0f;
		}
		
		if (angle > MaxPitchAngle)
			angle = MaxPitchAngle;
		else if (angle < MinPitchAngle)
			angle = MinPitchAngle;
		
		vel = PID_Calculate_Angle(&gm6020->epid, gm6020->gm6020.angle, angle);
		
		gm6020->repet = 0;
	}
	else
	{
		gm6020->repet++;
	}
	float current = PID_Calculate(&gm6020->ipid, gm6020->gm6020.speed, vel);

	uint8_t txbuf[4] = {0};
	txbuf[2] = (int16_t)current >> 8 & 0xFF;
	txbuf[3] = (int16_t)current & 0xFF;

	SendPitchInstruction(txbuf);
	return true;
}

bool Pitch_Pid_Debug(gm6020_handle_t *gm6020, bool sw1, bool sw2)
{
	if (gm6020 == NULL)
		return false;

	static float vel = 0.0f;

	//    static float angle = 188.0f;
	//	   if(sw1 == true)
	//    {
	//        angle = 170.0f;
	//    }else if(sw2 == true)
	//    {
	//        angle = 200.0f;
	//    }else if(sw1 == false && sw2 == false)
	//    {
	//        angle = 188.0f;
	//    }

	//   if(gm6020->repet == OutRingRepetTime)
	//   {
	////       angle = sw1 == true ? MaxPitchAngle : MinPitchAngle;
	//         vel = PID_Calculate_Angle(&gm6020->epid,gm6020->gm6020.angle,angle);
	//       gm6020->repet = 0;
	//   }else
	//   {
	//       gm6020->repet++;
	//   }

	if (sw1 == true)
	{
		vel = 40.0f;
	}
	else if (sw2 == true)
	{
		vel = -40.0f;
	}
	else if (sw1 == false && sw2 == false)
	{
		vel = 0.0f;
	}
	float current = PID_Calculate(&gm6020->ipid, gm6020->gm6020.speed, vel);

	uint8_t txbuf[4] = {0};
	txbuf[2] = (int16_t)current >> 8 & 0xFF;
	txbuf[3] = (int16_t)current & 0xFF;

	SendPitchInstruction(txbuf);
	return true;
}
