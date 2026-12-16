#ifndef CANFILTERINIT_H
#define CANFILTERINIT_H

#include "can.h"

typedef enum {

    CANHandler_Undefined = 0,
    CAN1InitError,
    CAN1FilterConfigFilterError,
    CAN1StartError,
    CAN1ActivateNotificationError,
    CAN1Filter_OK,

    CAN2InitError,
    CAN2FilterConfigFilterError,
    CAN2StartError,
    CAN2ActivateNotificationError,
    CAN2Filter_OK,
} CAN_Filter_State_t;

CAN_Filter_State_t CAN_Filter_Init(void);

#endif