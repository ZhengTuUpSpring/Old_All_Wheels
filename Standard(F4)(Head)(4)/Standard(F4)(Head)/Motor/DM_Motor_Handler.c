#include "DM_Motor_Handler.h"
#include "M3508Handler.h"

DM_4310_Handle_t DM_4310;

//#define VKp 0.0f
//#define VKi 0.0f
//#define VKd 1.775f

#define PITCH_MAX_ANGLE 131.48f
#define PITCH_MIN_ANGLE 82.54f

#define VKp 0.00155f
#define VKi 0.0005f
#define VKd 0.0f

//#define PKp 0.054f
//#define PKi 0.0f
//#define Pkd	0.00f

//#define VKp 0.00374999992f
//#define VKi 0.00200000009f
//#define VKd 0.0f

#define PKp 0.090f
#define PKi 0.0f
#define Pkd 0.0f

typedef void (*DM_Motor_Reso_Fun)(DM_Motor_Handle_t *dm, uint8_t *can_rx_buf);

bool DM_4310_Init(DM_4310_Handle_t *dm_4310)
{
	if (dm_4310 == NULL)
		return false;
	if (!DM_Motor_Init(&dm_4310->dm))
		return false;
	float pid[5] = {PKp, PKi, Pkd, 1.0f, 10.0f};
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
	//	DM_Motor_Modif_Mode(&dm_4310->dm,MIT);
	//	vTaskDelay(pdMS_TO_TICKS(3));

	//	DM_Motor_Read_Pmax(&dm_4310->dm);
	//	vTaskDelay(pdMS_TO_TICKS(5));
	//
	//	DM_Motor_Read_Vmax(&dm_4310->dm);
	//	vTaskDelay(pdMS_TO_TICKS(5));
	//
	//	DM_Motor_Read_Imax(&dm_4310->dm);
	//	vTaskDelay(pdMS_TO_TICKS(5));

	//	DM_Motor_Read_V_Kp(&dm_4310->dm);
	//	vTaskDelay(pdMS_TO_TICKS(5));
	//	DM_Motor_Read_V_Ki(&dm_4310->dm);
	//	vTaskDelay(pdMS_TO_TICKS(5));

	DM_Motor_Write_V_Kp(&dm_4310->dm, VKp);
	vTaskDelay(pdMS_TO_TICKS(3));
	DM_Motor_Write_V_Ki(&dm_4310->dm, VKi);
	vTaskDelay(pdMS_TO_TICKS(3));
	////
	//	DM_Motor_Write_P_Kp(&dm_4310->dm,PKp);
	//	vTaskDelay(pdMS_TO_TICKS(3));
	//	DM_Motor_Write_P_K795i(&dm_4310->dm,PKi);
	//	vTaskDelay(pdMS_TO_TICKS(3));
	//	DM_Motor_Write_Current_Position_As_ZeroPoint(&dm_4310->dm);
	//	vTaskDelay(pdMS_TO_TICKS(3));
	//	DM_Motor_Store_Register();
	//	vTaskDelay(pdMS_TO_TICKS(10));

	//	DM_Motor_Write_Current_Position_As_ZeroPoint(&dm_4310->dm);
	//	vTaskDelay(pdMS_TO_TICKS(5));
	//	DM_Motor_Store_Register();
	//	vTaskDelay(pdMS_TO_TICKS(5));

	DM_Motor_Enable(&dm_4310->dm);
	vTaskDelay(pdMS_TO_TICKS(50));
	return true;
}

float target_vel = 0.0f;
void DM_4310_Agl_LoopControl(DM_4310_Handle_t *dm_4310, float real, float exp)
{
	target_vel = PID_Calculate_Angle(&dm_4310->pid, real, exp);
	DM_Motor_Velovity_Control(&dm_4310->dm, target_vel);
	//	DM_Motor_Mit_Control(&dm_4310->dm,0.0f,target_vel,0.0f,VKd,0.0f);
}

void DM_4310_Agl_Vel_LoopControl(DM_4310_Handle_t *dm_4310, float real, float exp, float vel)
{
	float target_vel = 0.0f;
	target_vel = PID_Calculate_Angle(&dm_4310->pid, real, exp) + vel;
	//	 DM_Motor_Mit_Control(&dm_4310->dm,0.0f,target_vel,0.0f,VKd,0.0f);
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

extern VTM_Handle_t Vtm;

/* 达妙 4310 pitch 控制，签名与 GM6020 版一致，供 StartPitchTask 直接调用。
 * speed: 右摇杆 Y / 鼠标 Y，积分成目标角；angle_diff: 自瞄俯仰偏差；
 * auto_flag: 1=自瞄（偏差叠加），0=手动（摇杆积分）。 */
bool DM_4310_Pitch_Control(DM_4310_Handle_t *dm4310, int16_t speed, float angle_diff, bool auto_flag)
{
	if (dm4310 == NULL)
		return false;

	static float pos = 110.0f;   /* 上电目标角，与机械安装零点对应，需现场标定 */

	pos = auto_flag ? pos + angle_diff : pos + speed / 1000.0f;

	/* 机械限位，防止顶到结构件 */
	if (pos > PITCH_MAX_ANGLE) pos = PITCH_MAX_ANGLE;
	else if (pos < PITCH_MIN_ANGLE) pos = PITCH_MIN_ANGLE;

	DM_4310_Agl_LoopControl(dm4310, dm4310->dm.Position, pos);
	return true;
}
