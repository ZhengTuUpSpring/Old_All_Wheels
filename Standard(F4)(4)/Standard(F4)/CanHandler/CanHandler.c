#include "CanHandler.h"

CAN_TxTypeDef_t ChassisTxHandle;
CAN_TxTypeDef_t GimbalTxHandle;
CAN_TxTypeDef_t SuperCapCtrHandle;
CAN_TxTypeDef_t SuperCapInitHandle;
CAN_TxTypeDef_t fireHandle;
CAN_TxTypeDef_t IMUTXHandle;
CAN_TxTypeDef_t DR162HeadHandle;
CAN_TxTypeDef_t DR162TailHandle;

void CAN_Init(void)
{
    CAN_Filter_Init();
    CAN_TxHandle_Init(&ChassisTxHandle, &hcan1, ChassisTxId, 0, CAN_ID_STD, CAN_RTR_DATA, 8, DISABLE);
    CAN_TxHandle_Init(&GimbalTxHandle, &hcan1, GimbalTxId, 0, CAN_ID_STD, CAN_RTR_DATA, 2, DISABLE);
    CAN_TxHandle_Init(&SuperCapCtrHandle, &hcan2, SendSuperCapId, 0, CAN_ID_STD, CAN_RTR_DATA, 4, DISABLE);   //0x300
    CAN_TxHandle_Init(&SuperCapInitHandle, &hcan2, SuperCapInitId, 0, CAN_ID_STD, CAN_RTR_DATA, 1, DISABLE);  //0x301
    CAN_TxHandle_Init(&fireHandle, &hcan2, fireInitId, 0, CAN_ID_STD, CAN_RTR_DATA, 6, DISABLE);
    CAN_TxHandle_Init(&IMUTXHandle, &hcan2, IMUID_TX_Up, 0, CAN_ID_STD, CAN_RTR_DATA, 8, DISABLE);
    CAN_TxHandle_Init(&DR162HeadHandle, &hcan2, DR162HeadId, 0, CAN_ID_STD, CAN_RTR_DATA, 8, DISABLE);
    CAN_TxHandle_Init(&DR162TailHandle, &hcan2, DR162TailId, 0, CAN_ID_STD, CAN_RTR_DATA, 7, DISABLE);
}

CAN_TxState_t SendChassisInstruction(uint8_t *txbuf)
{
    return CAN_Send_Msg(&ChassisTxHandle, txbuf);
}

CAN_TxState_t SendGimbalInstruction(uint8_t *txbuf)
{
    return CAN_Send_Msg(&GimbalTxHandle, txbuf);
}

CAN_TxState_t SendSupCapCtrInstruction(uint8_t *txbuf)
{
    return CAN_Send_Msg(&SuperCapCtrHandle, txbuf);
}

CAN_TxState_t SendSupCapInitInstruction(uint8_t *txbuf)
{
    return CAN_Send_Msg(&SuperCapInitHandle, txbuf);
}

CAN_TxState_t fireInitInstruction(uint8_t *txbuf)
{
    return CAN_Send_Msg(&fireHandle, txbuf);
}

CAN_TxState_t SendIMUInitInstruction(uint8_t *txbuf)
{
    return CAN_Send_Msg(&IMUTXHandle, txbuf);
}

CAN_TxState_t SendDR162HeadInstruction(uint8_t *txbuf)
{
    return CAN_Send_Msg(&DR162HeadHandle, txbuf);
}

CAN_TxState_t SendDR162TailInstruction(uint8_t *txbuf)
{
    return CAN_Send_Msg(&DR162TailHandle, txbuf);
}
