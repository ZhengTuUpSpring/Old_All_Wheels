#ifndef BSPCAN_H
#define BSPCAN_H

#include "can.h"

typedef enum {
    CAN1_TxError = 0,
    CAN1_GetTxMailboxesFreeLevelError,
    CAN1_TxOK,
    CAN2_TxError,
    CAN2_GetTxMailboxesFreeLevelError,
    CAN2_TxOK,

    CAN_TxError
} CAN_TxState_t;

typedef struct
{
    CAN_HandleTypeDef *hcan;
    CAN_TxHeaderTypeDef CAN_TxStructure;
} CAN_TxTypeDef_t;

typedef void *CAN_TxHandle_t;

CAN_TxHandle_t CAN_TxHandle_Init(CAN_TxTypeDef_t *can_txstruct, CAN_HandleTypeDef *hcan, uint32_t StdId, uint32_t ExtId, uint32_t IDE, uint32_t RTR, uint32_t DLC, FunctionalState TransmitGlobalTime);
CAN_TxState_t CAN_Send_Msg(const CAN_TxTypeDef_t *can_txstruct, const uint8_t *data);

#endif