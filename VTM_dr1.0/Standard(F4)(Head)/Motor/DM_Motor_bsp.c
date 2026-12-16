#include "DM_Motor_bsp.h"

#define Control_Mode_Register 0x0A
#define Pmax_Register 0x15
#define Vmax_Register 0x16
#define Imax_Register 0x17
#define Current_Pos_Register 0x50
#define Output_Pos_Register 0x51
#define V_Kp_Register 0x19
#define V_Ki_Register 0x1A
#define P_Kp_Register 0x1B
#define P_Ki_Register 0x1C

bool DM_Motor_Init(DM_Motor_Handle_t *dm)
{
	if (dm == NULL)
		return false;
	dm->Motor_Id = 0;
	dm->status = 0;
	dm->Position = 0.0f;
	dm->Velocity = 0.0f;
	dm->Current = 0.0f;
	dm->T_mos = 0.0f;
	dm->T_Rotor = 0.0f;
	dm->Pmax = 0.0f;
	dm->Vmax = 0.0f;
	dm->Imax = 0.0f;
	dm->CurPos = 0.0f;
	dm->OutPos = 0.0f;
	dm->V_Kp = 0.0f;
	dm->V_Ki = 0.0f;
	dm->P_Kp = 0.0f;
	dm->P_Ki = 0.0f;
	dm->mode = 0;
	dm->recv_type = Recv_Normal;
	return true;
}

void DM_Motor_Enable(DM_Motor_Handle_t *dm)
{
	dm->recv_type = Recv_Normal;
	uint8_t txbuf[8];

	txbuf[0] = 0xFF;
	txbuf[1] = 0xFF;
	txbuf[2] = 0xFF;
	txbuf[3] = 0xFF;
	txbuf[4] = 0xFF;
	txbuf[5] = 0xFF;
	txbuf[6] = 0xFF;
	txbuf[7] = 0xFC;

	SendDM_MotorInstruction(txbuf);
}

void DM_Motor_Diable(DM_Motor_Handle_t *dm)
{
	dm->recv_type = Recv_Normal;
	uint8_t txbuf[8];

	txbuf[0] = 0xFF;
	txbuf[1] = 0xFF;
	txbuf[2] = 0xFF;
	txbuf[3] = 0xFF;
	txbuf[4] = 0xFF;
	txbuf[5] = 0xFF;
	txbuf[6] = 0xFF;
	txbuf[7] = 0xFD;

	SendDM_MotorInstruction(txbuf);
}

void DM_Motor_Write_Current_Position_As_ZeroPoint(DM_Motor_Handle_t *dm)
{
	dm->recv_type = Recv_Normal;
	uint8_t txbuf[8];

	txbuf[0] = 0xFF;
	txbuf[1] = 0xFF;
	txbuf[2] = 0xFF;
	txbuf[3] = 0xFF;
	txbuf[4] = 0xFF;
	txbuf[5] = 0xFF;
	txbuf[6] = 0xFF;
	txbuf[7] = 0xFE;

	SendDM_MotorInstruction(txbuf);
}

void DM_Motor_Clear_Error(DM_Motor_Handle_t *dm)
{
	dm->recv_type = Recv_Normal;
	uint8_t txbuf[8];

	txbuf[0] = 0xFF;
	txbuf[1] = 0xFF;
	txbuf[2] = 0xFF;
	txbuf[3] = 0xFF;
	txbuf[4] = 0xFF;
	txbuf[5] = 0xFF;
	txbuf[6] = 0xFF;
	txbuf[7] = 0xFB;

	SendDM_MotorInstruction(txbuf);
}

/* 无符号线性映射（含限幅），用于达妙 MIT 帧编码，避免有符号 int16 溢出 */
static uint16_t float_to_uint(float x, float x_min, float x_max, int bits)
{
	if (x < x_min) x = x_min;
	else if (x > x_max) x = x_max;
	float span = x_max - x_min;
	return (uint16_t)((x - x_min) * ((float)((1 << bits) - 1)) / span);
}

/* 取当前电机的有效量程：开机读寄存器成功则用电机 Flash 真实值，否则用 4310 默认值 */
static float DM_Get_Pmax(const DM_Motor_Handle_t *dm)
{
	return (dm->Pmax > 1.0f && dm->Pmax <= 100.0f) ? dm->Pmax : 12.5f;
}

static float DM_Get_Vmax(const DM_Motor_Handle_t *dm)
{
	return (dm->Vmax > 1.0f && dm->Vmax <= 100.0f) ? dm->Vmax : 30.0f;
}

static float DM_Get_Tmax(const DM_Motor_Handle_t *dm)
{
	return (dm->Imax > 0.5f && dm->Imax <= 100.0f) ? dm->Imax : 10.0f;
}

void DM_Motor_Mit_Control(DM_Motor_Handle_t *dm, float pos, float vel, float Kp, float Kd, float I)
{
	dm->recv_type = Recv_Normal;
	/* 安全保护：未收到有效反馈前强制零刚度零力矩，防上电猛冲 */
	if (dm->Motor_Id == 0)
	{
		pos = 0.0f;
		vel = 0.0f;
		Kp  = 0.0f;
		Kd  = 0.0f;
		I   = 0.0f;
	}

	float pmax = DM_Get_Pmax(dm);
	float vmax = DM_Get_Vmax(dm);
	float tmax = DM_Get_Tmax(dm);

	uint16_t pos_tmp = float_to_uint(pos, -pmax, pmax, 16);
	uint16_t vel_tmp = float_to_uint(vel, -vmax, vmax, 12);
	uint16_t kp_tmp  = float_to_uint(Kp,  0.0f, 500.0f, 12);
	uint16_t kd_tmp  = float_to_uint(Kd,  0.0f, 5.0f,   12);
	uint16_t tor_tmp = float_to_uint(I,   -tmax, tmax,  12);

	uint8_t txbuf[8];
	txbuf[0] = (uint8_t)(pos_tmp >> 8);
	txbuf[1] = (uint8_t)(pos_tmp & 0xFF);
	txbuf[2] = (uint8_t)(vel_tmp >> 4);
	txbuf[3] = (uint8_t)(((vel_tmp & 0x0F) << 4) | ((kp_tmp >> 8) & 0x0F));
	txbuf[4] = (uint8_t)(kp_tmp & 0xFF);
	txbuf[5] = (uint8_t)(kd_tmp >> 4);
	txbuf[6] = (uint8_t)(((kd_tmp & 0x0F) << 4) | ((tor_tmp >> 8) & 0x0F));
	txbuf[7] = (uint8_t)(tor_tmp & 0xFF);

	SendDM_MotorInstruction(txbuf);
}

void DM_Motor_PosVel_Control(DM_Motor_Handle_t *dm, float position, float velocity)
{
	dm->recv_type = Recv_Normal;
	uint8_t txbuf[8];

	memcpy(&txbuf[0], &position, sizeof(float));
	memcpy(&txbuf[4], &velocity, sizeof(float));

	SendDM_MotorPosVelInstruction(txbuf);
}

void DM_Motor_Velovity_Control(DM_Motor_Handle_t *dm, float velocity)
{
	dm->recv_type = Recv_Normal;
	if (dm->Motor_Id == 0)
		velocity = 0.0f;
	uint8_t txbuf[8] = {0};

	memcpy(&txbuf[0], &velocity, sizeof(float));
	SendDM_MotorVelTxInstruction(txbuf);
}

void DM_Motor_ForPst_Control(DM_Motor_Handle_t *dm, float pos, uint16_t vel, uint16_t current)
{
	dm->recv_type = Recv_Normal;
	uint8_t txbuf[8];
	memcpy(&txbuf[0], &pos, sizeof(float));
	memcpy(&txbuf[4], &vel, sizeof(uint16_t));
	memcpy(&txbuf[6], &current, sizeof(uint16_t));
	SendDM_MotorForPosInstruction(txbuf);
}

void DM_Motor_Read_Register(uint8_t RID)
{
	uint8_t txbuf[8] = {0};
	txbuf[0] = DM_MotorId & 0xFF;
	txbuf[1] = DM_MotorId >> 8 & 0xFF;
	txbuf[2] = 0x33;
	txbuf[3] = RID;
	SendDM_MotorParaInstruction(txbuf);
}

void DM_Motor_Write_Register(uint8_t RID, uint8_t *data)
{
	uint8_t txbuf[8] = {0};

	txbuf[0] = DM_MotorId & 0xFF;
	txbuf[1] = DM_MotorId >> 8 & 0xFF;
	txbuf[2] = 0x55;
	txbuf[3] = RID;
	txbuf[4] = data[0];
	txbuf[5] = data[1];
	txbuf[6] = data[2];
	txbuf[7] = data[3];

	SendDM_MotorParaInstruction(txbuf);
}

void DM_Motor_Store_Register(void)
{
	uint8_t txbuf[8] = {0};

	txbuf[0] = DM_MotorId & 0xFF;
	txbuf[1] = DM_MotorId >> 8 & 0xFF;
	txbuf[2] = 0xAA;
	txbuf[3] = 0x01;

	SendDM_MotorParaInstruction(txbuf);
}

void DM_Motor_Read_Mode(DM_Motor_Handle_t *dm)
{
	dm->recv_type = Recv_ControlMode;
	DM_Motor_Read_Register(Control_Mode_Register);
}

void DM_Motor_Modif_Mode(DM_Motor_Handle_t *dm, DM_Motor_Control_Mode mode)
{
	dm->recv_type = Recv_ControlMode;
	uint8_t txbuf[4] = {0};
	txbuf[0] = mode;
	DM_Motor_Write_Register(Control_Mode_Register, txbuf);
}

void DM_Motor_Read_Pmax(DM_Motor_Handle_t *dm)
{
	dm->recv_type = Recv_Pmax;
	DM_Motor_Read_Register(Pmax_Register);
}

void DM_Motor_Write_Pmax(DM_Motor_Handle_t *dm, float pmax)
{
	dm->recv_type = Recv_Pmax;
	uint32_t p;
	memcpy(&p, &pmax, sizeof(float));

	DM_Motor_Write_Register(Pmax_Register, (uint8_t *)&p);
}

void DM_Motor_Read_Vmax(DM_Motor_Handle_t *dm)
{
	dm->recv_type = Recv_Vmax;
	DM_Motor_Read_Register(Vmax_Register);
}

void DM_Motor_Write_Vmax(DM_Motor_Handle_t *dm, float vmax)
{
	dm->recv_type = Recv_Vmax;
	uint32_t v;
	memcpy(&v, &vmax, sizeof(float));

	DM_Motor_Write_Register(Vmax_Register, (uint8_t *)&v);
}

void DM_Motor_Read_Imax(DM_Motor_Handle_t *dm)
{
	dm->recv_type = Recv_Imax;
	DM_Motor_Read_Register(Imax_Register);
}

void DM_Motor_Write_Imax(DM_Motor_Handle_t *dm, float imax)
{
	dm->recv_type = Recv_Imax;
	uint32_t i;
	memcpy(&i, &imax, sizeof(float));

	DM_Motor_Write_Register(Imax_Register, (uint8_t *)&i);
}

void DM_Motor_Read_Current_Pos(DM_Motor_Handle_t *dm)
{
	dm->recv_type = Recv_CurPos;
	DM_Motor_Read_Register(Output_Pos_Register);
}

void DM_Motor_Read_Output_Pos(DM_Motor_Handle_t *dm)
{
	dm->recv_type = Recv_OutPos;
	DM_Motor_Read_Register(Output_Pos_Register);
}

void DM_Motor_Read_V_Kp(DM_Motor_Handle_t *dm)
{
	dm->recv_type = Recv_V_Kp;
	DM_Motor_Read_Register(V_Kp_Register);
}

void DM_Motor_Read_V_Ki(DM_Motor_Handle_t *dm)
{
	dm->recv_type = Recv_V_Ki;
	DM_Motor_Read_Register(V_Ki_Register);
}

void DM_Motor_Read_P_Kp(DM_Motor_Handle_t *dm)
{
	dm->recv_type = Recv_P_Kp;
	DM_Motor_Read_Register(P_Kp_Register);
}

void DM_Motor_Read_P_Ki(DM_Motor_Handle_t *dm)
{
	dm->recv_type = Recv_P_Ki;
	DM_Motor_Read_Register(P_Ki_Register);
}

void DM_Motor_Write_V_Kp(DM_Motor_Handle_t *dm, float V_Kp)
{
	dm->recv_type = Recv_V_Kp;
	uint8_t txbuf[4];
	memcpy(txbuf, &V_Kp, sizeof(float));
	DM_Motor_Write_Register(V_Kp_Register, txbuf);
}

void DM_Motor_Write_V_Ki(DM_Motor_Handle_t *dm, float V_Ki)
{
	dm->recv_type = Recv_V_Ki;
	uint8_t txbuf[4];
	memcpy(txbuf, &V_Ki, sizeof(float));
	DM_Motor_Write_Register(V_Ki_Register, txbuf);
}

void DM_Motor_Write_P_Kp(DM_Motor_Handle_t *dm, float P_Kp)
{
	dm->recv_type = Recv_P_Kp;
	uint8_t txbuf[4];
	memcpy(txbuf, &P_Kp, sizeof(float));
	DM_Motor_Write_Register(P_Kp_Register, txbuf);
}

void DM_Motor_Write_P_Ki(DM_Motor_Handle_t *dm, float P_Ki)
{
	dm->recv_type = Recv_P_Ki;
	uint8_t txbuf[4];
	memcpy(txbuf, &P_Ki, sizeof(float));
	DM_Motor_Write_Register(P_Ki_Register, txbuf);
}

float int_to_float(int x_int, float x_min, float x_max, int bits)
{
	/* converts unsigned int to float, given range and number of bits */
	float span = x_max - x_min;
	float offset = x_min;
	return ((float)x_int) * span / ((float)((1 << bits) - 1)) + offset;
}

void DM_Motor_RecvData(DM_Motor_Handle_t *dm, uint8_t *rxbuf)
{
	/* 位置是 16 位无符号偏移码 (0x0000 -> -PMAX, 0x8000 -> 0, 0xFFFF -> +PMAX) */
	uint16_t raw_pos = (uint16_t)((rxbuf[1] << 8) | rxbuf[2]);
	uint16_t raw_vel = (uint16_t)(((rxbuf[3] << 4) | ((rxbuf[4] >> 4) & 0x0F)) & 0x0FFF); /* 12 位 */
	uint16_t raw_cur = (uint16_t)((((rxbuf[4] & 0x0F) << 8) | rxbuf[5]) & 0x0FFF);         /* 12 位 */

	dm->Motor_Id = rxbuf[0] & 0xF;
	dm->status = (rxbuf[0] >> 4) & 0xF;

	/* 按电机实际 PMAX/VMAX/TMAX 线性还原（未读到时回退 12.5 / 30 / 10） */
	float pmax = DM_Get_Pmax(dm);
	float vmax = DM_Get_Vmax(dm);
	float tmax = DM_Get_Tmax(dm);

	dm->Position = int_to_float(raw_pos, -pmax, pmax, 16) * 180.0f / 3.14159265f; /* deg */
	dm->Velocity = int_to_float(raw_vel, -vmax, vmax, 12);                         /* rad/s */
	dm->Current  = int_to_float(raw_cur, -tmax, tmax, 12);                         /* N·m */

	dm->T_mos = (float)rxbuf[6];
	dm->T_Rotor = (float)rxbuf[7];
}

void DM_Motor_Recv_Mode(DM_Motor_Handle_t *dm, uint8_t *rxbuf)
{
	if ((rxbuf[2] == 0x33 || rxbuf[2] == 0x55) && rxbuf[3] == Control_Mode_Register)
	{
		dm->mode = (DM_Motor_Control_Mode)rxbuf[4];
	}
}

void DM_Motor_Recv_Pmax(DM_Motor_Handle_t *dm, uint8_t *rxbuf)
{
	if ((rxbuf[2] == 0x33 || rxbuf[2] == 0x55) && rxbuf[3] == Pmax_Register)
	{
		memcpy(&dm->Pmax, &rxbuf[4], sizeof(float));
	}
}

void DM_Motor_Recv_Vmax(DM_Motor_Handle_t *dm, uint8_t *rxbuf)
{
	if ((rxbuf[2] == 0x33 || rxbuf[2] == 0x55) && rxbuf[3] == Vmax_Register)
	{
		memcpy(&dm->Vmax, &rxbuf[4], sizeof(float));
	}
}

void DM_Motor_Recv_Imax(DM_Motor_Handle_t *dm, uint8_t *rxbuf)
{
	if ((rxbuf[2] == 0x33 || rxbuf[2] == 0x55) && rxbuf[3] == Imax_Register)
	{
		memcpy(&dm->Imax, &rxbuf[4], sizeof(float));
	}
}

void DM_Motor_Recv_CurPos(DM_Motor_Handle_t *dm, uint8_t *rxbuf)
{
	memcpy(&dm->CurPos, &rxbuf[4], sizeof(float));
}

void DM_Motor_Recv_OutPos(DM_Motor_Handle_t *dm, uint8_t *rxbuf)
{
	memcpy(&dm->OutPos, &rxbuf[4], sizeof(float));
}

void DM_Motor_Recv_V_Kp(DM_Motor_Handle_t *dm, uint8_t *rxbuf)
{
	memcpy(&dm->V_Kp, &rxbuf[4], sizeof(float));
}

void DM_Motor_Recv_V_Ki(DM_Motor_Handle_t *dm, uint8_t *rxbuf)
{
	memcpy(&dm->V_Ki, &rxbuf[4], sizeof(float));
}

void DM_Motor_Recv_P_Kp(DM_Motor_Handle_t *dm, uint8_t *rxbuf)
{
	memcpy(&dm->P_Kp, &rxbuf[4], sizeof(float));
}

void DM_Motor_Recv_P_Ki(DM_Motor_Handle_t *dm, uint8_t *rxbuf)
{
	memcpy(&dm->P_Ki, &rxbuf[4], sizeof(float));
}
