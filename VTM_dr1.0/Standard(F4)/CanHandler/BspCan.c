#include "BspCan.h"

CAN_TxHandle_t CAN_TxHandle_Init(CAN_TxTypeDef_t *can_txstruct, CAN_HandleTypeDef *hcan, uint32_t StdId, uint32_t ExtId, uint32_t IDE, uint32_t RTR, uint32_t DLC, FunctionalState TransmitGlobalTime)
{
    if (can_txstruct == NULL)
        return 0;
    can_txstruct->hcan = hcan;
    can_txstruct->CAN_TxStructure.StdId = StdId;
    can_txstruct->CAN_TxStructure.ExtId = ExtId;
    can_txstruct->CAN_TxStructure.IDE = IDE;
    can_txstruct->CAN_TxStructure.RTR = RTR;
    can_txstruct->CAN_TxStructure.DLC = DLC;
    can_txstruct->CAN_TxStructure.TransmitGlobalTime = TransmitGlobalTime;
    return ((CAN_TxHandle_t)can_txstruct);
}

CAN_TxState_t CAN_Send_Msg(const CAN_TxTypeDef_t *can_txstruct, const uint8_t *data)
{
    uint32_t TxMailbox;
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if (can_txstruct->hcan->Instance == CAN1)
    {
        if (HAL_CAN_AddTxMessage(can_txstruct->hcan, &can_txstruct->CAN_TxStructure, (uint8_t *)data, &TxMailbox) != HAL_OK)
        {
            __set_PRIMASK(primask);
            return CAN1_TxError;
        }
        if (HAL_CAN_GetTxMailboxesFreeLevel(can_txstruct->hcan) == 0)
        {
            __set_PRIMASK(primask);
            return CAN1_GetTxMailboxesFreeLevelError;
        }
        __set_PRIMASK(primask);
        return CAN1_TxOK;
    }
    else if (can_txstruct->hcan->Instance == CAN2)
    {
        if (HAL_CAN_AddTxMessage(can_txstruct->hcan, &can_txstruct->CAN_TxStructure, (uint8_t *)data, &TxMailbox) != HAL_OK)
        {
            __set_PRIMASK(primask);
            return CAN2_TxError;
        }
        if (HAL_CAN_GetTxMailboxesFreeLevel(can_txstruct->hcan) == 0)
        {
            __set_PRIMASK(primask);
            return CAN2_GetTxMailboxesFreeLevelError;
        }
        __set_PRIMASK(primask);
        return CAN2_TxOK;
    }
    __set_PRIMASK(primask);
    return CAN_TxError;
}