#include "GM6020_Handler.h"
#include "Hipnuc.h"
#include "M3508Handler.h"
#include "VTM03.h"

#define IKP 500.0f
#define IKI 1.0f // 5.5f
#define IKD 1.0f

#define EKP 1.0f
#define EKI 0.01f
#define EKD 2.0f

#define FEEDFORWARD_GAIN 0.08f
#define KFF_magflag 1.5f

extern int magflag;
extern M3508_SinRing_t Wheel[4];
extern Hipnuc_Handle_t Hip;

/* DWT 周期计数器：用 CPU 周期级分辨率实测时间间隔，用于前馈求导时计算真实 dt */
static uint32_t Gimbal_CycleCnt(void)
{
    static uint8_t init = 0;
    if (!init)
    {
        CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;   /* 使能 DWT 调试单元 */
        DWT->CYCCNT = 0;
        DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;              /* 启动周期计数器 */
        init = 1;
    }
    return DWT->CYCCNT;
}

bool Gimbal_Init(gm6020_handle_t *gm6020)
{
    if (gm6020 == NULL)
        return false;
	
    float ipid[5] = {IKP, IKI, IKD, 25000.0f, 25000.0f};
    float epid[5] = {EKP, EKI, EKD, 1300.0f, 1300.0f};
    return GM6020_Init(gm6020, ipid, epid, Inc_Pid, Pos_Pid);
}

bool Gimbal_Control(gm6020_handle_t *gm6020, float coordinate_angle, int16_t speed, uint8_t sw, float angle_diff, bool auto_flag)
{
    if (gm6020 == NULL)
        return false;

    static float pos = 0.0f;
    static float vel = 0.0f;
    if (auto_flag == 1)
    {
        if (magflag == 1)
        {
			if(angle_diff < 0) pos = angle_diff + coordinate_angle + KFF_magflag * angle_diff;
            pos = angle_diff + coordinate_angle;
        }
        else
        {
            pos = angle_diff + coordinate_angle;
        }
    }
    else
    {
        pos += speed / 1200.0f;
    }
    if (pos > 360.0f) pos -= 360.0f;
    else if (pos < 0) pos += 360.0f;

    /* 目标角速度前馈：提前把电机带到目标移动的速度上 */
    static float pos_last = 0.0f;
    static uint32_t cyc_last = 0;                 /* 上一次调用的 DWT 周期计数值 */

    /* 实测本次与上次调用之间的时间间隔 dt（秒）*/
    uint32_t cyc_now = Gimbal_CycleCnt();
    float dt = (cyc_last != 0) ? (float)(cyc_now - cyc_last) / (float)SystemCoreClock : 0.0f;
    cyc_last = cyc_now;

    float dpos = pos - pos_last;

    if (dpos > 180.0f) dpos -= 360.0f;
    else if (dpos < -180.0f) dpos += 360.0f;

    pos_last = pos;

    /* 首拍或 dt 异常（任务被打断/溢出）时退回标称 1ms 周期，避免除零或放大噪声 */
    if (dt <= 0.0001f || dt > 0.1f) dt = 0.001f;
    float pos_vel = dpos / dt;
	if (pos_vel < -50.0f || pos_vel > 50.0f) pos_vel=0;
    float Kf = (auto_flag == 1) ? FEEDFORWARD_GAIN * pos_vel : 0.0f;    /* 仅自瞄时启用前馈 */

    /* 一阶低通：滤掉前馈噪声，避免自瞄时前馈抖动 */
    static float Kf_f = 0.0f;
    /* 目标消失（auto_flag==0）或目标突然停下（角速度≈0）时立即切断前馈，避免残留前馈把云台带过头 */
    if (auto_flag == 0 || (pos_vel > -4.0f && pos_vel < 4.0f))
    {
        Kf_f = 0.0f;
        /* 注意：不清零 pos_last，否则下一次 dpos = pos - 0 会算出假的速度尖峰 */
    }
    else
    {
        Kf_f = 0.35f * Kf_f + 0.65f * Kf;
    }

    int16_t wmag = Get_Chassis_Wmag(&Wheel[0]);

    if (gm6020->repet == OutRingRepetTime)
    {
        switch (sw)
        {
			case 0:
				vel = PID_Calculate_Angle(&gm6020->epid, coordinate_angle, pos) + Kf_f;
				break;
			case 1:
				vel = PID_Calculate_Angle(&gm6020->epid, coordinate_angle, pos) + Kf_f;
				break;
			case 2:
				vel = PID_Calculate_Angle(&gm6020->epid, coordinate_angle, pos) + Kf_f;
				break;
        }
        gm6020->repet = 0;
    }
    else
    {
        gm6020->repet++;
    }
    float current = PID_Calculate(&gm6020->ipid, gm6020->gm6020.speed, vel - wmag / 44.0f);

    uint8_t txbuf[8] = {0};
    txbuf[0] = (int16_t)current >> 8 & 0xFF;
    txbuf[1] = (int16_t)current & 0xFF;

    SendGimbalInstruction(txbuf);

    return true;
}