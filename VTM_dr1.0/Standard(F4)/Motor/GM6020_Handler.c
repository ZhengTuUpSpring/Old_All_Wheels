#include "GM6020_Handler.h"
#include "Hipnuc.h"
#include "M3508Handler.h"
#include "VTM03.h"

#define IKP 500.0f
#define IKI 8.0f // 5.5f
#define IKD 0.0f

#define EKP 1.4f
#define EKI 0.005f
#define EKD 1.0f  

/* 外环积分限幅严格远小于 EKP*180，彻底杜绝 360° 环面积分死锁疯转 */
#define EPID_MAX_IOUT 25.0f
#define EPID_MAX_OUT  250.0f
/* 误差大于该角度时暂停/衰减外环积分（积分分离），防止大幅转向或扰动期间积分打满 */
#define EPID_INTEGRAL_SEP_DEG 20.0f

/* 上电自动归中到机械正前方 (gm6020.angle == 0°) 的斜坡步长：0.25°/2ms = 125°/s，平滑不猛甩 */
#define GIMBAL_CENTER_RAMP_STEP_DEG 0.25f
#define GIMBAL_CENTER_DONE_DEG      0.5f

/* 底盘轮速(RPM)换算到底盘旋转角速度(RPM)的分母：约 19.2 * R / r，落地含全向轮侧滑适当取 55 防过补偿 */
#define CHASSIS_WMAG_FF_DIV 55.0f

#define FEEDFORWARD_GAIN 0.08f
#define KFF_magflag 1.5f

extern int magflag;
extern M3508_SinRing_t Wheel[4];
extern Hipnuc_Handle_t Hip;

static float gimbal_target_pos       = 0.0f;
static float gimbal_target_vel       = 0.0f;
static float gimbal_center_goal      = 0.0f;
static bool  gimbal_pos_inited       = false;
static bool  gimbal_boot_centered    = false;
static bool  gimbal_centering_active = false;

/* 自瞄 Yaw 新帧步进参数 (Keil Watch 可直接在线精调) */
volatile float gYawAutoGain     = 0.6f; /* 新帧阻尼增益 (防相机延迟过冲) *///原本0.35f
volatile float gYawAutoDeadband = 0.20f; /* 死区(°) */
volatile float gYawAutoMaxStep  = 6.0f;  /* 单帧最大步进(°) */

static inline float wrap_angle_0_360(float deg)
{
    while (deg >= 360.0f) deg -= 360.0f;
    while (deg < 0.0f)    deg += 360.0f;
    return deg;
}

static inline float shortest_angle_diff(float target_deg, float current_deg)
{
    float diff = target_deg - current_deg;
    while (diff > 180.0f)  diff -= 360.0f;
    while (diff < -180.0f) diff += 360.0f;
    return diff;
}

static void pid_clear_state(Pid_t *pid)
{
    if (pid == NULL) return;
    pid->Err[0] = 0.0f;
    pid->Err[1] = 0.0f;
    pid->Err[2] = 0.0f;
    pid->Pout   = 0.0f;
    pid->Iout   = 0.0f;
    pid->Dout   = 0.0f;
    pid->Tout   = 0.0f;
}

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
    float epid[5] = {EKP, EKI, EKD, EPID_MAX_IOUT, EPID_MAX_OUT};
    gimbal_target_pos       = 0.0f;
    gimbal_target_vel       = 0.0f;
    gimbal_center_goal      = 0.0f;
    gimbal_pos_inited       = false;
    gimbal_boot_centered    = false;
    gimbal_centering_active = false;
    return GM6020_Init(gm6020, ipid, epid, Inc_Pid, Pos_Pid);
}

void Gimbal_Reset(gm6020_handle_t *gm6020, float coordinate_angle, bool imu_online)
{
    if (gm6020 == NULL)
        return;

    pid_clear_state(&gm6020->ipid);
    pid_clear_state(&gm6020->epid);
    gm6020->repet = OutRingRepetTime;
    gimbal_target_vel = 0.0f;
    gimbal_centering_active = false;

    if (imu_online)
    {
        gimbal_target_pos = wrap_angle_0_360(coordinate_angle);
        gimbal_pos_inited = true;
    }
    else
    {
        gimbal_pos_inited = false;
    }

    uint8_t txbuf[8] = {0};
    SendGimbalInstruction(txbuf);
}

bool Gimbal_Control(gm6020_handle_t *gm6020, float coordinate_angle, int16_t speed, uint8_t sw, float angle_diff, bool auto_flag, bool auto_new_frame)
{
    if (gm6020 == NULL)
        return false;

    /* IMU 掉线/未就绪时绝对禁止用卡死角度跑闭环，直接清空状态并输出 0 电流防疯转 */
    if (!Hip.online)
    {
        Gimbal_Reset(gm6020, coordinate_angle, false);
        return false;
    }

    /* 上电后首次同时获得有效的 6020 编码器角与 IMU 角：
       根据 gm6020.angle 到 0°(机械正前方)的最短角度差，换算出对应的 IMU 目标角并启动斜坡平滑归中 */
    if (!gimbal_boot_centered)
    {
        float mech_err = shortest_angle_diff(0.0f, gm6020->gm6020.angle);
        gimbal_target_pos       = wrap_angle_0_360(coordinate_angle);
        gimbal_center_goal      = wrap_angle_0_360(coordinate_angle + mech_err);
        gimbal_pos_inited       = true;
        gimbal_boot_centered    = true;
        gimbal_centering_active = (mech_err > GIMBAL_CENTER_DONE_DEG || mech_err < -GIMBAL_CENTER_DONE_DEG);
    }
    else if (!gimbal_pos_inited)
    {
        /* 运行中短暂掉线恢复时，保持当前朝向不重新归中 */
        gimbal_target_pos = wrap_angle_0_360(coordinate_angle);
        gimbal_pos_inited = true;
    }

    if (auto_flag == 1)
    {
        gimbal_centering_active = false;
        if (auto_new_frame)
        {
            float db = gYawAutoDeadband;
            if (angle_diff >= db || angle_diff <= -db)
            {
                float gain = gYawAutoGain;
                if (gain < 0.0f)      gain = 0.0f;
                else if (gain > 1.0f) gain = 1.0f;

                float step = gain * angle_diff;
                float max_step = gYawAutoMaxStep;
                if (max_step > 0.0f)
                {
                    if (step > max_step)       step = max_step;
                    else if (step < -max_step) step = -max_step;
                }
                gimbal_target_pos = coordinate_angle + step;
            }
        }
        /* 两帧视觉数据之间保持 gimbal_target_pos 不变，避免旧帧反复累加 */
    }
    else if (gimbal_centering_active)
    {
        /* 归中过程中若操作手主动拨动 Yaw，立刻交出控制权 */
        if (speed != 0)
        {
            gimbal_centering_active = false;
            gimbal_target_pos += speed / 1200.0f;
        }
        else
        {
            float rem = shortest_angle_diff(gimbal_center_goal, gimbal_target_pos);
            if (rem > GIMBAL_CENTER_RAMP_STEP_DEG)
            {
                gimbal_target_pos += GIMBAL_CENTER_RAMP_STEP_DEG;
            }
            else if (rem < -GIMBAL_CENTER_RAMP_STEP_DEG)
            {
                gimbal_target_pos -= GIMBAL_CENTER_RAMP_STEP_DEG;
            }
            else
            {
                gimbal_target_pos = gimbal_center_goal;
                gimbal_centering_active = false;
            }
        }
    }
    else
    {
        gimbal_target_pos += speed / 1200.0f;
    }
    gimbal_target_pos = wrap_angle_0_360(gimbal_target_pos);
    float pos = gimbal_target_pos;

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

    if (gm6020->repet >= OutRingRepetTime)
    {
        float saved_iout = gm6020->epid.Iout;
        switch (sw)
        {
			case 0:
			case 1:
			case 2:
			default:
				gimbal_target_vel = PID_Calculate_Angle(&gm6020->epid, coordinate_angle, pos) + Kf_f;
				break;
        }
        /* 积分分离：大误差时不允许外环积分继续累加，并缓慢衰减，避免过冲/锁死 */
        if (gm6020->epid.Err[0] > EPID_INTEGRAL_SEP_DEG || gm6020->epid.Err[0] < -EPID_INTEGRAL_SEP_DEG)
        {
            gm6020->epid.Iout = saved_iout * 0.9f;
            float tout = gm6020->epid.Pout + gm6020->epid.Iout + gm6020->epid.Dout;
            if (tout > gm6020->epid.Max_Out) tout = gm6020->epid.Max_Out;
            else if (tout < -gm6020->epid.Max_Out) tout = -gm6020->epid.Max_Out;
            gm6020->epid.Tout = tout;
            gimbal_target_vel = tout + Kf_f;
        }
        gm6020->repet = 0;
    }
    else
    {
        gm6020->repet++;
    }

    /* 仅在小陀螺模式(magflag == 1)启用底盘轮速前馈（w_mag > 0 时 wmag < 0 且 gm6020.angle 增大，
       故抵消前馈为 -wmag / CHASSIS_WMAG_FF_DIV）；跟随模式关闭前馈避免耦合 */
    float chassis_ff = (magflag == 1) ? (-(float)wmag / CHASSIS_WMAG_FF_DIV) : 0.0f;
    float current = PID_Calculate(&gm6020->ipid, gm6020->gm6020.speed, gimbal_target_vel + chassis_ff);

    uint8_t txbuf[8] = {0};
    txbuf[0] = (int16_t)current >> 8 & 0xFF;
    txbuf[1] = (int16_t)current & 0xFF;

    SendGimbalInstruction(txbuf);

    return true;
}