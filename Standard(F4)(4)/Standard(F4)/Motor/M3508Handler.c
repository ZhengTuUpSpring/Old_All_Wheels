#include "M3508Handler.h"
#include "MyTaskHandler.h"
#include "Power_Control.h"
#include "math.h"
#include "stdlib.h"
#include "string.h"
#include "usart.h"

#define SQRT2_OVER_2 0.70710678118
#define OuterRing_Repeat_Time 15

#define KP 8.0f
#define KI 0.5f
#define KD 0.0f

#define Chassis_Wmag_Epid_Repeat 5

#define EKp 4.0f
#define Eki 0.0f
#define Ekd 3.0f

#define IKp 2.0f
#define Iki 0.0f
#define Ikd 5.0f

/* 小陀螺转速：由慢到快再到慢(余弦变化) */
#define Spin_Mag_Max    660.0f   /* 最快转速 */
#define Spin_Mag_Min    460.0f   /* 最慢转速 */
#define Spin_Mag_Period 2000.0f  /* 慢->快->慢 一个周期时长(ms) */

Pid_t Chassis_Wmag_Ipid;
Pid_t Chassis_Wmag_Epid;
int magflag = 0;
extern osEventFlagsId_t ChassisInfoHandle;
extern Chassis_Power_Modul_t Chassis_Power_Modul;
extern gm6020_handle_t Gimbal;

bool Chassis_Init(M3508_SinRing_t *wheel)
{
    float pid[5] = {KP, KI, KD, 16384.0f, 16384.0f};
	
	float cha_Epid[5] = {EKp, Eki, Ekd, 500.0f, 1000.0f};
    float cha_Ipid[5] = {IKp, Iki, Ikd, 1000.0f, 1000.0f};
    for (uint8_t i = 0; i < 4; i++)
    {
        M3508_SinRing_Init(&wheel[i], pid, Inc_Pid);
    }
	
	Pid_Handle_Init(&Chassis_Wmag_Epid, cha_Epid, Pos_Pid);
    Pid_Handle_Init(&Chassis_Wmag_Ipid, cha_Ipid, Pos_Pid);
    return true;
}

static inline float YawAxis_Cal(float exp, SteerYawAxis_t *yawaxis)
{
    exp = fmod(exp, 360.0f);
    exp = exp < 0.0f ? exp + 360.0f : exp;
    if (yawaxis->i == OuterRing_Repeat_Time)
    {
        PID_Calculate_Angle(&yawaxis->extpid, yawaxis->yaw.Angle, exp);
        yawaxis->i = 0;
    }
    else
        yawaxis->i++;
    return PID_Calculate(&yawaxis->inspid, yawaxis->yaw.Velocity, yawaxis->extpid.Tout);
}

int16_t Get_Chassis_Wmag(M3508_SinRing_t *wheel)
{
    int16_t wmag = 0;
    for (uint8_t i = 0; i < 4; i++)
    {
        wmag += wheel[i].m3508.Velocity;
    }
    wmag /= 4;
    return wmag;
}

static uint32_t spin_start_tick = 0; /* 小陀螺相位起点(ms) */
int16_t Chassis_Wmag_Epid_Number = 0;
float Chassis_Wmag_Target = 0.0f;

/* 小陀螺转速随时间余弦变化：-cos(0)=-1(慢) -> -cos(pi)=1(快) -> -cos(2pi)=-1(慢) */
static float Spin_Mag_Calc(bool entering)
{
    if (entering)
        spin_start_tick = HAL_GetTick();

    float t_ms = (float)(HAL_GetTick() - spin_start_tick);
    float phase = 2.0f * PI * t_ms / Spin_Mag_Period;
    float mid = (Spin_Mag_Max + Spin_Mag_Min) * 0.5f;
    float amp = (Spin_Mag_Max - Spin_Mag_Min) * 0.5f;
    return mid - amp * arm_cos_f32(phase);
}

bool Chassis_Control(M3508_SinRing_t *wheel, float x_mag, float y_mag, float w_mag,
                     bool mode, uint8_t rc_sw, bool key_sw, float angle)
{
	#if defined Power_Meter      //功率计模式
    SuperCap_Modify(&Chassis_Power_Modul, POWER_METER);
	#elif defined POWER_Control  //功率闭环模式
    SuperCap_Modify(&Chassis_Power_Modul, POWER_CONTROL);
	#endif

    for (uint8_t i = 0; i < 4; i++)
    {
        if (&wheel[i] == NULL)
            return false;
    }
    float x, y;

    angle = angle / 180.0f * PI;

    if (mode == false)
    {
        switch (rc_sw)
        {
			case 0:
				x = x_mag * arm_cos_f32(angle) - y_mag * arm_sin_f32(angle);
				y = x_mag * arm_sin_f32(angle) + y_mag * arm_cos_f32(angle);
			    if(Chassis_Wmag_Epid_Number == Chassis_Wmag_Epid_Repeat)
				{
					Chassis_Wmag_Epid_Number = 0;
					Chassis_Wmag_Target = PID_Calculate_Angle(&Chassis_Wmag_Epid, Gimbal.gm6020.angle, 0.0f);
				}
				Chassis_Wmag_Epid_Number += 1;
				w_mag = PID_Calculate(&Chassis_Wmag_Ipid, Gimbal.gm6020.speed, Chassis_Wmag_Target);
				magflag = 0;
				break;
			
			case 1:
				x = x_mag;
				y = y_mag;
				magflag = 0;
				break;
			
			case 2:
				x = x_mag * arm_cos_f32(angle) - y_mag * arm_sin_f32(angle);
				y = x_mag * arm_sin_f32(angle) + y_mag * arm_cos_f32(angle);
				w_mag = Spin_Mag_Calc(magflag == 0); /* 小陀螺转速慢->快->慢 */
				magflag = 1;
				break;
			
			default : break;
        }
    }
    else
    {
        if (key_sw == false)
        {
            x = x_mag * arm_cos_f32(angle) - y_mag * arm_sin_f32(angle);
            y = x_mag * arm_sin_f32(angle) + y_mag * arm_cos_f32(angle);
			if(Chassis_Wmag_Epid_Number == Chassis_Wmag_Epid_Repeat)
			{
				Chassis_Wmag_Epid_Number = 0;
				Chassis_Wmag_Target = PID_Calculate_Angle(&Chassis_Wmag_Epid, Gimbal.gm6020.angle, 0.0f);
			}
			Chassis_Wmag_Epid_Number += 1;
			w_mag = PID_Calculate(&Chassis_Wmag_Ipid, Gimbal.gm6020.speed, Chassis_Wmag_Target);
            magflag = 0;
        }
        else
        {
            x = x_mag * arm_cos_f32(angle) - y_mag * arm_sin_f32(angle);
            y = x_mag * arm_sin_f32(angle) + y_mag * arm_cos_f32(angle);
            w_mag = Spin_Mag_Calc(magflag == 0); /* 小陀螺转速慢->快->慢 */
            magflag = 1;
        }
    }

    float targetspeed[4];

    /* 全向轮解算 */

    targetspeed[0] =   y * arm_cos_f32(PI / 4.0f) - x * arm_cos_f32(PI / 4.0f) - w_mag;
    targetspeed[1] = -(y * arm_cos_f32(PI / 4.0f) + x * arm_cos_f32(PI / 4.0f) + w_mag);
    targetspeed[2] = -(y * arm_cos_f32(PI / 4.0f) - x * arm_cos_f32(PI / 4.0f) + w_mag);
    targetspeed[3] =   y * arm_cos_f32(PI / 4.0f) + x * arm_cos_f32(PI / 4.0f) - w_mag;

    targetspeed[0] *= Wheel_Speed_Scale_Factor;
    targetspeed[1] *= Wheel_Speed_Scale_Factor;
    targetspeed[2] *= Wheel_Speed_Scale_Factor;
    targetspeed[3] *= Wheel_Speed_Scale_Factor;

    uint8_t ChassisBuf[8] = {0};
    float power[4];

    float wheel_power = 0.0f;
    float forecast_wheel[4] = {0};

    for (uint8_t i = 0; i < 4; i++)
    {
        forecast_wheel[i] = PID_Calculate(&wheel[i].pid, wheel[i].m3508.Velocity, targetspeed[i]);
        power[i] = Forecast_Power_Cal(&Chassis_Power_Modul, &wheel[i], forecast_wheel[i]);
        wheel_power += power[i];
    }

    Chassis_Power_Modul.wheel.pre_chassis_power = wheel_power;

	#if defined(POWER_Limit)
    if (Chassis_Power_Modul.wheel.pre_chassis_power > Max_Power - Chassis_Power_Modul.supercap_power - 5.0f)
    {
        Power_Control(&Chassis_Power_Modul, &wheel[0], &forecast_wheel[0], power);
    }
	#endif

    float avaible_power = Max_Power - Chassis_Power_Modul.wheel.pre_chassis_power;
	if(avaible_power <= -SUPERCAP_MAX_DISCHARGE_POWER) avaible_power = -SUPERCAP_MAX_DISCHARGE_POWER;

    uint32_t Chassis_Power;
    memcpy(&Chassis_Power, &avaible_power, sizeof(float));

    ChassisBuf[0] = (int16_t)forecast_wheel[0] >> 8;
    ChassisBuf[1] = (int16_t)forecast_wheel[0] & 0xFF;
    ChassisBuf[2] = (int16_t)forecast_wheel[1] >> 8;
    ChassisBuf[3] = (int16_t)forecast_wheel[1] & 0xFF;
    ChassisBuf[4] = (int16_t)forecast_wheel[2] >> 8;
    ChassisBuf[5] = (int16_t)forecast_wheel[2] & 0xFF;
    ChassisBuf[6] = (int16_t)forecast_wheel[3] >> 8;
    ChassisBuf[7] = (int16_t)forecast_wheel[3] & 0xFF;

    SendSupCapCtrInstruction((uint8_t *)&Chassis_Power);
    SendChassisInstruction(ChassisBuf);
    return true;
}
