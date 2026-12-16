#include "CanHandler.h"

CAN_TxTypeDef_t LaunchTxHandle;
CAN_TxTypeDef_t PitchTxHandle;

CAN_TxTypeDef_t VTMHeadTxHandle;
CAN_TxTypeDef_t VTMTailTxHandle;
CAN_TxTypeDef_t VTMResetTxHandle;
CAN_TxTypeDef_t DR16UpToDownTxHandle;

CAN_TxTypeDef_t DM_MotorPosVelTxHandle;
CAN_TxTypeDef_t DM_MotorVelTxHandle;
CAN_TxTypeDef_t DM_MotorForPosTxHandle;
CAN_TxTypeDef_t DM_MotorTxHandle;
CAN_TxTypeDef_t DM_MotorParaTxHandle;

void CAN_Init(void)
{
	CAN_Filter_Init();
	CAN_TxHandle_Init(&LaunchTxHandle, &hcan1, LaunchTxId, 0, CAN_ID_STD, CAN_RTR_DATA, 6, DISABLE);
	CAN_TxHandle_Init(&PitchTxHandle, &hcan1, PitchTxId, 0, CAN_ID_STD, CAN_RTR_DATA, 4, DISABLE);

	CAN_TxHandle_Init(&DM_MotorPosVelTxHandle, &hcan1, DM_MotorPosVelId, 0, CAN_ID_STD, CAN_RTR_DATA, 8, DISABLE);
	CAN_TxHandle_Init(&DM_MotorVelTxHandle, &hcan1, DM_MotorVelId, 0, CAN_ID_STD, CAN_RTR_DATA, 8, DISABLE);
	CAN_TxHandle_Init(&DM_MotorForPosTxHandle, &hcan1, DM_MotorForPosId, 0, CAN_ID_STD, CAN_RTR_DATA, 8, DISABLE);
	CAN_TxHandle_Init(&DM_MotorTxHandle, &hcan1, DM_MotorId, 0, CAN_ID_STD, CAN_RTR_DATA, 8, DISABLE);
	CAN_TxHandle_Init(&DM_MotorParaTxHandle, &hcan1, DM_MotorParaId, 0, CAN_ID_STD, CAN_RTR_DATA, 8, DISABLE);

	CAN_TxHandle_Init(&VTMHeadTxHandle, &hcan2, VTMHeadId, 0, CAN_ID_STD, CAN_RTR_DATA, 8, DISABLE);
	CAN_TxHandle_Init(&VTMTailTxHandle, &hcan2, VTMTailId, 0, CAN_ID_STD, CAN_RTR_DATA, 7, DISABLE);
	CAN_TxHandle_Init(&VTMResetTxHandle, &hcan2, VTMResetId, 0, CAN_ID_STD, CAN_RTR_DATA, 1, DISABLE);
	CAN_TxHandle_Init(&DR16UpToDownTxHandle, &hcan2, DR16UpToDownId, 0, CAN_ID_STD, CAN_RTR_DATA, 8, DISABLE);
}

CAN_TxState_t SendLaunchInstruction(uint8_t *txbuf)
{
	return CAN_Send_Msg(&LaunchTxHandle, txbuf);
}

CAN_TxState_t SendPitchInstruction(uint8_t *txbuf)
{
	return CAN_Send_Msg(&PitchTxHandle, txbuf);
}

CAN_TxState_t SendVTMHeadInstruction(uint8_t *txbuf)
{
	return CAN_Send_Msg(&VTMHeadTxHandle, txbuf);
}

CAN_TxState_t SendVTMTailInstruction(uint8_t *txbuf)
{
	return CAN_Send_Msg(&VTMTailTxHandle, txbuf);
}

CAN_TxState_t SendVTMResetInstruction(uint8_t *txbuf)
{
	return CAN_Send_Msg(&VTMResetTxHandle, txbuf);
}

CAN_TxState_t SendDR16UpToDownInstruction(uint8_t *txbuf)
{
	return CAN_Send_Msg(&DR16UpToDownTxHandle, txbuf);
}

/* 达妙电机发送诊断计数器（volatile，Keil Watch 直接查看） */
volatile uint32_t gDmCtrlTxCallCnt = 0;   /* 控制类(使能/清错/MIT)帧调用次数 */
volatile uint32_t gDmCtrlTxOkCnt   = 0;   /* 控制类帧发送成功次数 */
volatile uint32_t gDmVelTxCallCnt  = 0;   /* 速度控制帧调用次数 */
volatile uint32_t gDmVelTxOkCnt    = 0;   /* 速度控制帧发送成功次数 */
volatile uint32_t gDmCtrlTxStdId   = 0;   /* 控制帧实际使用的 CAN ID */
volatile uint32_t gDmVelTxStdId    = 0;   /* 速度帧实际使用的 CAN ID */
volatile uint32_t gDmLastTxState   = 0;   /* 最近一次发送返回状态 (2=CAN1_TxOK) */

CAN_TxState_t SendDM_MotorInstruction(const uint8_t *txbuf)
{
	CAN_TxState_t st;
	gDmCtrlTxCallCnt++;
	gDmCtrlTxStdId = DM_MotorTxHandle.CAN_TxStructure.StdId;
	st = CAN_Send_Msg(&DM_MotorTxHandle, txbuf);
	gDmLastTxState = (uint32_t)st;
	if (st == CAN1_TxOK || st == CAN1_GetTxMailboxesFreeLevelError)
	{
		gDmCtrlTxOkCnt++;
	}
	return st;
}

CAN_TxState_t SendDM_MotorPosVelInstruction(const uint8_t *txbuf)
{
	return CAN_Send_Msg(&DM_MotorPosVelTxHandle, txbuf);
}

CAN_TxState_t SendDM_MotorVelTxInstruction(const uint8_t *txbuf)
{
	CAN_TxState_t st;
	gDmVelTxCallCnt++;
	gDmVelTxStdId = DM_MotorVelTxHandle.CAN_TxStructure.StdId;
	st = CAN_Send_Msg(&DM_MotorVelTxHandle, txbuf);
	gDmLastTxState = (uint32_t)st;
	if (st == CAN1_TxOK || st == CAN1_GetTxMailboxesFreeLevelError)
	{
		gDmVelTxOkCnt++;
	}
	return st;
}

CAN_TxState_t SendDM_MotorForPosInstruction(const uint8_t *txbuf)
{
	return CAN_Send_Msg(&DM_MotorForPosTxHandle, txbuf);
}

CAN_TxState_t SendDM_MotorParaInstruction(const uint8_t *txbuf)
{
	return CAN_Send_Msg(&DM_MotorParaTxHandle, txbuf);
}