#ifndef GM6020_H
#define GM6020_H

#include "stdio.h"
#include "stdint.h"
#include "stdbool.h"
#include "PID.h"

#define OutRingRepetTime 5
#define GIMBAL_YAW_ZERO_OFFSET_DEG 195.0f

typedef struct
{
    float angle;
    int16_t speed;
    int16_t current;
    uint8_t temperature;
} gm6020;

typedef struct
{
    gm6020 gm6020;
    Pid_t ipid;
    Pid_t epid;
    uint8_t repet;
} gm6020_handle_t;

bool GM6020_Init(gm6020_handle_t *gm6020_handle, float ipid[5], float epid[5], Pid_Mode ipidmode, Pid_Mode epidmode);
bool GM6020_Data_Resolving(gm6020_handle_t *gm6020, const uint8_t *CAN_RX_BUF);

#endif