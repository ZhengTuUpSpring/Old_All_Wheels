#include "CanHandler.h"

CAN_TxTypeDef_t LaunchTxHandle;
CAN_TxTypeDef_t PitchTxHandle;

CAN_TxTypeDef_t VTMHeadTxHandle;
CAN_TxTypeDef_t VTMTailTxHandle;
CAN_TxTypeDef_t VTMResetTxHandle;

CAN_TxTypeDef_t DM_MotorPosVelTxHandle;
CAN_TxTypeDef_t DM_MotorVelTxHandle;
CAN_TxTypeDef_t DM_MotorForPosTxHandle;
CAN_TxTypeDef_t DM_MotorTxHandle;
CAN_TxTypeDef_t DM_MotorParaTxHandle;

void CAN_Init(void)
{
	CAN_Filter_Init();
	CAN_TxHandle_Init(&LaunchTxHandle,&hcan1,LaunchTxId,0,CAN_ID_STD,CAN_RTR_DATA,6,DISABLE);
	CAN_TxHandle_Init(&PitchTxHandle,&hcan1,PitchTxId,0,CAN_ID_STD,CAN_RTR_DATA,4,DISABLE);
	
	CAN_TxHandle_Init(&DM_MotorPosVelTxHandle,&hcan1,DM_MotorPosVelId,0,CAN_ID_STD,CAN_RTR_DATA,8,DISABLE);
	CAN_TxHandle_Init(&DM_MotorVelTxHandle,&hcan1,DM_MotorVelId,0,CAN_ID_STD,CAN_RTR_DATA,8,DISABLE);
	CAN_TxHandle_Init(&DM_MotorForPosTxHandle,&hcan1,DM_MotorForPosId,0,CAN_ID_STD,CAN_RTR_DATA,8,DISABLE);
	CAN_TxHandle_Init(&DM_MotorTxHandle,&hcan1,DM_MotorId,0,CAN_ID_STD,CAN_RTR_DATA,8,DISABLE);
	CAN_TxHandle_Init(&DM_MotorParaTxHandle,&hcan1,DM_MotorParaId,0,CAN_ID_STD,CAN_RTR_DATA,8,DISABLE);

	CAN_TxHandle_Init(&VTMHeadTxHandle,&hcan2,VTMHeadId,0,CAN_ID_STD,CAN_RTR_DATA,8,DISABLE);
	CAN_TxHandle_Init(&VTMTailTxHandle,&hcan2,VTMTailId,0,CAN_ID_STD,CAN_RTR_DATA,7,DISABLE);
	CAN_TxHandle_Init(&VTMResetTxHandle,&hcan2,VTMResetId,0,CAN_ID_STD,CAN_RTR_DATA,1,DISABLE);
	
}

CAN_TxState_t SendLaunchInstruction(uint8_t *txbuf)
{
	return CAN_Send_Msg(&LaunchTxHandle,txbuf);
}

CAN_TxState_t SendPitchInstruction(uint8_t *txbuf)
{
	return CAN_Send_Msg(&PitchTxHandle,txbuf);
}


CAN_TxState_t SendVTMHeadInstruction(uint8_t *txbuf)
{
	return CAN_Send_Msg(&VTMHeadTxHandle,txbuf);
}

CAN_TxState_t SendVTMTailInstruction(uint8_t *txbuf)
{
	return CAN_Send_Msg(&VTMTailTxHandle,txbuf);
}

CAN_TxState_t SendVTMResetInstruction(uint8_t *txbuf)
{
	return CAN_Send_Msg(&VTMResetTxHandle,txbuf);
}

/*´ïÃîµç»ú*/
CAN_TxState_t SendDM_MotorInstruction(const uint8_t *txbuf)
{
	return CAN_Send_Msg(&DM_MotorTxHandle,txbuf);
}

CAN_TxState_t SendDM_MotorPosVelInstruction(const uint8_t *txbuf)
{
	return CAN_Send_Msg(&DM_MotorPosVelTxHandle,txbuf);
}

CAN_TxState_t SendDM_MotorVelTxInstruction(const uint8_t *txbuf)
{
	return CAN_Send_Msg(&DM_MotorVelTxHandle,txbuf);
}

CAN_TxState_t SendDM_MotorForPosInstruction(const uint8_t *txbuf)
{
	return CAN_Send_Msg(&DM_MotorForPosTxHandle,txbuf);
}

CAN_TxState_t SendDM_MotorParaInstruction(const uint8_t *txbuf)
{
	return CAN_Send_Msg(&DM_MotorParaTxHandle,txbuf);
}




