#include "DM_Motor_Handler.h"
#include "M3508Handler.h"

DM_4310_Handle_t DM_4310;

/* pitch 零点/行程参数
 * dm.Position 与上位机同基准：水平零点≈0°，向上为负/向下为正(取决于安装方向)。
 * 上位机已在水平位置设零点并存入 Flash，故 HOME=0。
 * 上电目标是 0（回零点），由"缓速斜坡靠近保护"保证不猛冲、不顶死、不发烫。 */
#define PITCH_HOME_ANGLE 0.0f       /* 水平零点（上位机已设，dm.Position≈0） */
#define PITCH_UP_RANGE   24.48f     /* 相对零点往上行程，按需实测微调 */
#define PITCH_DOWN_RANGE 24.47f     /* 相对零点往下行程，按需实测微调 */

#define PITCH_MAX_ANGLE (PITCH_HOME_ANGLE + PITCH_UP_RANGE)
#define PITCH_MIN_ANGLE (PITCH_HOME_ANGLE - PITCH_DOWN_RANGE)

/* 备用速度环参数 */
#define VKp 0.0045f
#define VKi 0.0006f
#define VKd 0.0f

#define PKp 0.380f
#define PKi 0.0f
#define Pkd 0.0f
#define PITCH_MAX_VEL_RAD 5.0f   /* 外环最大速度指令(rad/s) */
#define PITCH_HOME_STEP   0.12f  /* 上电回零斜坡步长(度/2ms = 60°/s)，丝滑无抖 */
#define DM_DEG2RAD        0.0174532925f

volatile float gPitchVelDamp = 0.20f;   /* 速度模式阻尼系数 */

/* ============ MIT 模式参数（Keil Watch 可直接在线精调）============
 * 电机内部高频环输出：tau = Kp*(p_des - p) + Kd*(v_des - v) + t_ff
 * - gMitKp    : 刚度(N·m/rad)，越大按压越硬（常用 25~60）
 * - gMitKd    : 阻尼(N·m/(rad/s))，越大越稳不抖（常用 0.8~2.5）
 * - gMitKi    : 外环慢速积分力矩，自动抵消任意方向重力静差（0=关闭）
 * - gMitGravK : 重力前馈系数(N·m)，t_g = gMitGravK * cos(real_rad) */
volatile float   gMitKp        = 30.0f;
volatile float   gMitKd        = 1.20f;
volatile float   gMitKi        = 0.002f; /* 已加重力前馈，积分仅做微调兜底 */
volatile float   gMitGravK     = 0.30f;  /* 实测水平位维持力矩约 +0.29~0.35 N·m */
volatile uint8_t gDmCtrlMode   = 0;      /* 开机读到的电机模式：1=MIT 2=PosVel 3=Vel */
volatile float   gPitchMitTorq = 0.0f;   /* MIT 实际下发前馈力矩 t_ff (N·m) */

/* ============ pitch 遥控/回零诊断变量（Keil Watch 直接看）============ */
volatile int16_t gPitchSpeedIn   = 0;
volatile float   gPitchPosTarget = 0.0f;
volatile float   gPitchReal      = 0.0f;
volatile float   gPitchTargetVel = 0.0f;
volatile uint8_t gPitchAutoFlag  = 0;

typedef void (*DM_Motor_Reso_Fun)(DM_Motor_Handle_t *dm, uint8_t *can_rx_buf);

bool DM_4310_Init(DM_4310_Handle_t *dm_4310)
{
	if (dm_4310 == NULL)
		return false;
	if (!DM_Motor_Init(&dm_4310->dm))
		return false;
	float pid[5] = {PKp, PKi, Pkd, 0.6f, PITCH_MAX_VEL_RAD};
	if (!Pid_Handle_Init(&dm_4310->pid, pid, Pos_Pid))
	{
		return false;
	}
	return true;
}

bool DM_4310_Modify(DM_4310_Handle_t *dm_4310)
{
	if (dm_4310 == NULL)
		return false;

	/* 1) 开机自动读取上位机保存的控制模式(0x0A)：1=MIT, 2=PosVel, 3=Vel */
	for (uint8_t i = 0; i < 3 && dm_4310->dm.mode == 0; i++)
	{
		DM_Motor_Read_Mode(&dm_4310->dm);
		vTaskDelay(pdMS_TO_TICKS(10));
	}

	/* 若电机当前不是 MIT 模式，先切换 RAM 模式寄存器至 MIT (使能前写入有效) */
	if (dm_4310->dm.mode != MIT)
	{
		DM_Motor_Modif_Mode(&dm_4310->dm, MIT);
		vTaskDelay(pdMS_TO_TICKS(10));
		DM_Motor_Read_Mode(&dm_4310->dm);
		vTaskDelay(pdMS_TO_TICKS(10));
	}
	gDmCtrlMode = (uint8_t)dm_4310->dm.mode;

	/* 2) 读取电机 Flash 中的 PMAX/VMAX/TMAX，确保 MIT 编码与反馈解码与上位机完全一致 */
	DM_Motor_Read_Pmax(&dm_4310->dm);
	vTaskDelay(pdMS_TO_TICKS(10));
	DM_Motor_Read_Vmax(&dm_4310->dm);
	vTaskDelay(pdMS_TO_TICKS(10));
	DM_Motor_Read_Imax(&dm_4310->dm);
	vTaskDelay(pdMS_TO_TICKS(10));

	/* 3) 使能电机 */
	DM_Motor_Enable(&dm_4310->dm);
	vTaskDelay(pdMS_TO_TICKS(50));
	return true;
}

float target_vel = 0.0f;
/* MIT 模式高刚度位置+阻尼+速度前馈+重力补偿控制 */
static void DM_4310_Mit_LoopControl(DM_4310_Handle_t *dm_4310, float real_deg, float exp_deg, float vel_ff_rad, uint8_t homed)
{
	static float mit_iout = 0.0f;

	float kp = gMitKp;
	float kd = gMitKd;
	if (kp < 0.0f)   kp = 0.0f;
	else if (kp > 150.0f) kp = 150.0f;
	if (kd < 0.0f)   kd = 0.0f;
	else if (kd > 5.0f)   kd = 5.0f;

	if (vel_ff_rad > 4.0f)       vel_ff_rad = 4.0f;
	else if (vel_ff_rad < -4.0f) vel_ff_rad = -4.0f;

	if (!homed)
	{
		mit_iout = 0.0f;   /* 回零阶段不累积积分 */
	}
	else
	{
		float err_deg = exp_deg - real_deg;
		mit_iout += gMitKi * err_deg;
		if (mit_iout > 1.5f)       mit_iout = 1.5f;
		else if (mit_iout < -1.5f) mit_iout = -1.5f;
	}

	float real_rad = real_deg * DM_DEG2RAD;
	float exp_rad  = exp_deg  * DM_DEG2RAD;
	float t_ff = gMitGravK * arm_cos_f32(real_rad) + mit_iout;
	if (t_ff > 2.5f)       t_ff = 2.5f;
	else if (t_ff < -2.5f) t_ff = -2.5f;

	gPitchMitTorq = t_ff;
	target_vel    = vel_ff_rad;
	DM_Motor_Mit_Control(&dm_4310->dm, exp_rad, vel_ff_rad, kp, kd, t_ff);
}

void DM_4310_Agl_LoopControl(DM_4310_Handle_t *dm_4310, float real, float exp)
{
	float vel_cmd = PID_Calculate_Angle(&dm_4310->pid, real, exp) - gPitchVelDamp * dm_4310->dm.Velocity;
	if (vel_cmd > PITCH_MAX_VEL_RAD)       vel_cmd = PITCH_MAX_VEL_RAD;
	else if (vel_cmd < -PITCH_MAX_VEL_RAD) vel_cmd = -PITCH_MAX_VEL_RAD;
	target_vel = vel_cmd;
	DM_Motor_Velovity_Control(&dm_4310->dm, target_vel);
}

void DM_4310_Agl_Vel_LoopControl(DM_4310_Handle_t *dm_4310, float real, float exp, float vel)
{
	float target_vel = 0.0f;
	target_vel = PID_Calculate_Angle(&dm_4310->pid, real, exp) + vel;
	DM_Motor_Mit_Control(&dm_4310->dm, 0.0f, target_vel, 0.0f, VKd, 0.0f);
}

void DM_Motor_Reso_Data(DM_Motor_Handle_t *dm, uint8_t *can_rx_buf)
{
	DM_Motor_Reso_Fun fun[Recv_Count] = {DM_Motor_RecvData,    DM_Motor_Recv_Mode, DM_Motor_Recv_Pmax,
	                                     DM_Motor_Recv_Vmax,   DM_Motor_Recv_Imax, DM_Motor_Recv_CurPos,
	                                     DM_Motor_Recv_OutPos, DM_Motor_Recv_V_Kp, DM_Motor_Recv_V_Ki,
	                                     DM_Motor_Recv_P_Kp,   DM_Motor_Recv_P_Ki};
	fun[dm->recv_type](dm, can_rx_buf);
}

/* 达妙 4310 MIT 模式 Pitch 控制，签名与 GM6020 版一致，供 StartPitchTask 直接调用。
 * speed: 经 RC_Link 双链路仲裁后的右摇杆 Y / 鼠标 Y，积分成目标角；
 * angle_diff: 自瞄俯仰偏差；auto_flag: 1=自瞄，0=手动。 */
bool DM_4310_Pitch_Control(DM_4310_Handle_t *dm4310, int16_t speed, float angle_diff, bool auto_flag)
{
	if (dm4310 == NULL)
		return false;

	/* 反馈还没收到或电机未使能：绝不输出控制，避免 real=0 的巨大误差让电机猛冲 */
	if (dm4310->dm.Motor_Id == 0 || dm4310->dm.status != Enable)
		return false;

	static float pos = PITCH_HOME_ANGLE;     /* 目标角，上电初值=0(零点) */
	static float pos_cmd = PITCH_HOME_ANGLE; /* 平滑后的位置指令（消回零抖动与急停卡顿） */
	static float prev_pos_cmd = PITCH_HOME_ANGLE;
	static uint8_t inited = 0;
	static uint8_t homed = 0;                /* 是否已经完成首次回零 */

	float real = dm4310->dm.Position;
	if (!inited)
	{
		pos_cmd = real;                      /* 首拍从实际角度出发，避免上电阶跃冲击 */
		prev_pos_cmd = real;
		inited = 1;
	}

	/* ---- 目标角更新：遥控积分 / 自瞄叠加 ---- */
	if (auto_flag)
	{
		pos = real + angle_diff;             /* 自瞄：以当前实际角为基准叠加偏差 */
	}
	else
	{
		int16_t s = speed;
		if (s > -12 && s < 12) s = 0;        /* 中位死区 */
		/* 4310 安装方向：角度增大对应枪口向下，因此取负号使摇杆向上时抬头 */
		pos -= s / 2300.0f;
	}

	/* 机械限位：以水平零点为中心 */
	if (pos > PITCH_MAX_ANGLE) pos = PITCH_MAX_ANGLE;
	else if (pos < PITCH_MIN_ANGLE) pos = PITCH_MIN_ANGLE;

	/* ---- 回零平滑斜坡 + 急停防卡顿微平滑 ---- */
	if (!homed)
	{
		float diff = pos - pos_cmd;
		if (diff > PITCH_HOME_STEP)       pos_cmd += PITCH_HOME_STEP;
		else if (diff < -PITCH_HOME_STEP) pos_cmd -= PITCH_HOME_STEP;
		else
		{
			pos_cmd = pos;
			if ((pos - real) < 3.0f && (pos - real) > -3.0f)
				homed = 1;
		}
	}
	else
	{
		pos_cmd += 0.25f * (pos - pos_cmd);
	}

	/* 计算指令角速度前馈(rad/s)，用于 MIT 模式消除高速移动时的 Kd 滞后 */
	float vel_ff_rad = (pos_cmd - prev_pos_cmd) / 0.002f * DM_DEG2RAD;
	prev_pos_cmd = pos_cmd;

	/* 诊断变量 */
	gPitchSpeedIn   = speed;
	gPitchPosTarget = pos;
	gPitchReal      = real;
	gPitchAutoFlag  = auto_flag ? 1 : 0;

	/* 固定走 MIT 控制律 */
	DM_4310_Mit_LoopControl(dm4310, real, pos_cmd, vel_ff_rad, homed);
	gPitchTargetVel = target_vel;
	return true;
}
