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

#define Chassis_Wmag_Epid_Repeat 1       /* 外环与内环同步平滑更新，消除 10ms 阶跃冲击 */
#define Chassis_Follow_Stop_Db   1.5f    /* 停止锁死死区(°)：进入该范围且停稳后锁死静止 */
#define Chassis_Follow_Start_Db  3.0f    /* 滞回启动死区(°)：锁死后偏超该角度才重新启动跟随 */
#define Chassis_Follow_Speed_Dz  1.5f    /* 死区内底盘自身转速静止阈值(RPM) */
#define Chassis_Wheel_To_Rpm_Div 55.0f   /* 3508 平均轮速(RPM) -> 底盘旋转角速度(RPM) 换算比 */

/* 底盘跟随串级 PID（保留完整角度外环 + 底盘角速度内环）：
   内环改用底盘自身轮速换算出的底盘角速度，彻底切断“底盘内环 <-> gm6020.speed <-> 云台”的双向耦合自激 */
#define EKp 0.8f
#define Eki 0.0f
#define Ekd 1.5f

#define IKp 5.0f
#define Iki 0.0f
#define Ikd 0.0f

/* 小陀螺转速：由慢到快再到慢(余弦变化)；无超电 60W 条件下平移时按比例降速让出功率裕量 */
#define Spin_Mag_Max            660.0f   /* 原地最快转速 */
#define Spin_Mag_Min            460.0f   /* 原地最慢转速 */
#define Spin_Mag_Period         2000.0f  /* 慢->快->慢 一个周期时长(ms) */
#define Spin_Move_Min_Ratio     0.55f    /* 满速平移时小陀螺转速最低保留比例 */
#define Spin_Angle_Lead_Sec     0.03f    /* 小陀螺高速平移时的旋转角超前补偿时间(s) */

Pid_t Chassis_Wmag_Ipid;
Pid_t Chassis_Wmag_Epid;
int magflag = 0;
extern osEventFlagsId_t ChassisInfoHandle;
extern Chassis_Power_Modul_t Chassis_Power_Modul;
extern gm6020_handle_t Gimbal;

bool Chassis_Init(M3508_SinRing_t *wheel)
{
    float pid[5] = {KP, KI, KD, 16384.0f, 16384.0f};
	
	float cha_Epid[5] = {EKp, Eki, Ekd, 20.0f, 45.0f};
    float cha_Ipid[5] = {IKp, Iki, Ikd, 100.0f, 350.0f};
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
    int32_t wmag_sum = 0;
    for (uint8_t i = 0; i < 4; i++)
    {
        wmag_sum += wheel[i].m3508.Velocity;
    }
    return (int16_t)(wmag_sum / 4);
}

static uint32_t spin_start_tick = 0; /* 小陀螺相位起点(ms) */
int16_t Chassis_Wmag_Epid_Number = 0;
float Chassis_Wmag_Target = 0.0f;
static bool chassis_follow_locked = false;

static void Chassis_Follow_Pid_Reset(void)
{
    Chassis_Wmag_Epid.Err[0] = Chassis_Wmag_Epid.Err[1] = Chassis_Wmag_Epid.Err[2] = 0.0f;
    Chassis_Wmag_Epid.Pout = Chassis_Wmag_Epid.Iout = Chassis_Wmag_Epid.Dout = Chassis_Wmag_Epid.Tout = 0.0f;
    Chassis_Wmag_Ipid.Err[0] = Chassis_Wmag_Ipid.Err[1] = Chassis_Wmag_Ipid.Err[2] = 0.0f;
    Chassis_Wmag_Ipid.Pout = Chassis_Wmag_Ipid.Iout = Chassis_Wmag_Ipid.Dout = Chassis_Wmag_Ipid.Tout = 0.0f;
    Chassis_Wmag_Target = 0.0f;
    Chassis_Wmag_Epid_Number = Chassis_Wmag_Epid_Repeat;
    chassis_follow_locked = false;
}

/* 底盘跟随串级 PID 计算（角度外环 -> 底盘自身角速度内环，带滞回死区、连续软起步与主动刹车阻尼） */
static float Chassis_Follow_Calc(M3508_SinRing_t *wheel)
{
    float angle_err = 0.0f - Gimbal.gm6020.angle;
    while (angle_err > 180.0f)  angle_err -= 360.0f;
    while (angle_err < -180.0f) angle_err += 360.0f;

    /* 底盘实测顺时针角速度(RPM)：w_mag > 0 时四轮 Velocity < 0，因此取负号使顺时针为正 */
    float actual_cw_rpm = -(float)Get_Chassis_Wmag(wheel) / Chassis_Wheel_To_Rpm_Div;

    /* 1. 滞回锁死：已对正静止后，只有误差超过 Start_Db(3°) 才重新启动跟随 */
    if (chassis_follow_locked)
    {
        if (angle_err >= -Chassis_Follow_Start_Db && angle_err <= Chassis_Follow_Start_Db)
        {
            Chassis_Wmag_Target = 0.0f;
            Chassis_Wmag_Ipid.Err[0] = 0.0f;
            Chassis_Wmag_Ipid.Tout = 0.0f;
            return 0.0f;
        }
        chassis_follow_locked = false;
        Chassis_Wmag_Epid.Err[0] = Chassis_Wmag_Epid.Err[1] = 0.0f;
    }

    /* 2. 连续软死区：扣除 Stop_Db(1.5°) 后平滑起步，消除死区边界阶跃 */
    float eff_real = 0.0f;
    if (angle_err > Chassis_Follow_Stop_Db)
    {
        eff_real = -(angle_err - Chassis_Follow_Stop_Db);
    }
    else if (angle_err < -Chassis_Follow_Stop_Db)
    {
        eff_real = -(angle_err + Chassis_Follow_Stop_Db);
    }

    if (Chassis_Wmag_Epid_Number >= Chassis_Wmag_Epid_Repeat)
    {
        Chassis_Wmag_Epid_Number = 0;
        if (eff_real == 0.0f)
        {
            Chassis_Wmag_Target = 0.0f;
            Chassis_Wmag_Epid.Err[0] = 0.0f;
        }
        else
        {
            Chassis_Wmag_Target = PID_Calculate_Angle(&Chassis_Wmag_Epid, eff_real, 0.0f);
        }
    }
    Chassis_Wmag_Epid_Number += 1;

    /* 3. 回到 Stop_Db 内且底盘自身角速度已刹停 -> 进入滞回锁死静止态 */
    if (eff_real == 0.0f &&
        actual_cw_rpm >= -Chassis_Follow_Speed_Dz && actual_cw_rpm <= Chassis_Follow_Speed_Dz)
    {
        chassis_follow_locked = true;
        Chassis_Wmag_Ipid.Err[0] = 0.0f;
        Chassis_Wmag_Ipid.Tout = 0.0f;
        return 0.0f;
    }

    /* Watch 实测证实：w_mag > 0 会使 gm6020.angle 增大（此前取负号导致底盘逃离 0° 并在 178°~190° 来回撞墙）；
       因此当 gm6020.angle > 0（Chassis_Wmag_Target < 0）时，需要输出 w_mag < 0 把 angle 拉回 0°，
       且 actual_cw_rpm 与 w_mag 同号，故直接将 Chassis_Wmag_Target 作为内环目标即构成稳定负反馈 */
    float target_cw_rpm = Chassis_Wmag_Target;
    return PID_Calculate(&Chassis_Wmag_Ipid, actual_cw_rpm, target_cw_rpm);
}

/* 小陀螺转速随时间余弦变化：-cos(0)=-1(慢) -> -cos(pi)=1(快) -> -cos(2pi)=-1(慢)，
   同时在有前后左右平移输入时自动降低旋转分量，避免 60W 功率被小陀螺吃满导致无法平移 */
static float Spin_Mag_Calc(bool entering, float x_mag, float y_mag)
{
    if (entering)
        spin_start_tick = HAL_GetTick();

    float t_ms = (float)(HAL_GetTick() - spin_start_tick);
    float phase = 2.0f * PI * t_ms / Spin_Mag_Period;
    float mid = (Spin_Mag_Max + Spin_Mag_Min) * 0.5f;
    float amp = (Spin_Mag_Max - Spin_Mag_Min) * 0.5f;
    float base_spin = mid - amp * arm_cos_f32(phase);

    float move_norm = sqrtf(x_mag * x_mag + y_mag * y_mag) / 660.0f;
    if (move_norm > 1.0f)
        move_norm = 1.0f;
    float spin_scale = 1.0f - (1.0f - Spin_Move_Min_Ratio) * move_norm;
    return base_spin * spin_scale;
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
    float x = 0.0f, y = 0.0f;

    /* 小陀螺下根据当前底盘实测角速度做少量超前角补偿，减小高速平移偏斜 */
    float angle_deg = angle;
    bool is_spin_mode = (!mode && rc_sw == 2) || (mode && key_sw);
    if (is_spin_mode)
    {
        int16_t wmag_fb = Get_Chassis_Wmag(wheel);
        angle_deg += ((float)wmag_fb / Chassis_Wheel_To_Rpm_Div) * 6.0f * Spin_Angle_Lead_Sec;
    }
    angle = angle_deg / 180.0f * PI;

    if (mode == false)
    {
        switch (rc_sw)
        {
			case 0:
				x = x_mag * arm_cos_f32(angle) - y_mag * arm_sin_f32(angle);
				y = x_mag * arm_sin_f32(angle) + y_mag * arm_cos_f32(angle);
				w_mag = Chassis_Follow_Calc(wheel);
				magflag = 0;
				break;
			
			case 1:
				x = x_mag;
				y = y_mag;
				Chassis_Follow_Pid_Reset();
				magflag = 0;
				break;
			
			case 2:
				x = x_mag * arm_cos_f32(angle) - y_mag * arm_sin_f32(angle);
				y = x_mag * arm_sin_f32(angle) + y_mag * arm_cos_f32(angle);
				Chassis_Follow_Pid_Reset();
				w_mag = Spin_Mag_Calc(magflag == 0, x_mag, y_mag); /* 小陀螺转速慢->快->慢，平移时自动降速 */
				magflag = 1;
				break;
			
			default:
				x = 0.0f;
				y = 0.0f;
				w_mag = 0.0f;
				Chassis_Follow_Pid_Reset();
				magflag = 0;
				break;
        }
    }
    else
    {
        if (key_sw == false)
        {
            x = x_mag * arm_cos_f32(angle) - y_mag * arm_sin_f32(angle);
            y = x_mag * arm_sin_f32(angle) + y_mag * arm_cos_f32(angle);
            w_mag = Chassis_Follow_Calc(wheel);
            magflag = 0;
        }
        else
        {
            x = x_mag * arm_cos_f32(angle) - y_mag * arm_sin_f32(angle);
            y = x_mag * arm_sin_f32(angle) + y_mag * arm_cos_f32(angle);
            Chassis_Follow_Pid_Reset();
            w_mag = Spin_Mag_Calc(magflag == 0, x_mag, y_mag); /* 小陀螺转速慢->快->慢，平移时自动降速 */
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
        if (Power_Control(&Chassis_Power_Modul, &wheel[0], &forecast_wheel[0], power))
        {
            /* 抗积分饱和回写：把功率限幅后的实际电流写回增量式 PID，防止四轮 Tout 长期顶死 ±16384 吃掉平移差速 */
            for (uint8_t i = 0; i < 4; i++)
            {
                wheel[i].pid.Tout = forecast_wheel[i];
            }
        }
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
