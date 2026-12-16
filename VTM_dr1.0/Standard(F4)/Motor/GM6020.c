#include "GM6020.h"

bool GM6020_Init(gm6020_handle_t *gm6020, float ipid[5], float epid[5], Pid_Mode ipidmode, Pid_Mode epidmode)
{
    if (gm6020 == NULL || ipid == NULL || epid == NULL)
        return false;
    Pid_Handle_Init(&gm6020->ipid, ipid, ipidmode);
    Pid_Handle_Init(&gm6020->epid, epid, epidmode);
    gm6020->repet = OutRingRepetTime;
    gm6020->gm6020.angle = 0.0f;
    gm6020->gm6020.speed = 0;
    gm6020->gm6020.current = 0;
    gm6020->gm6020.temperature = 0;
    return true;
}

bool GM6020_Data_Resolving(gm6020_handle_t *gm6020, const uint8_t *CAN_RX_BUF)
{
    if (gm6020 == NULL || CAN_RX_BUF == NULL)
        return false;
    gm6020->gm6020.angle = (float)(CAN_RX_BUF[0] << 8 | CAN_RX_BUF[1]) / 8191.0f * 360.0f;
    gm6020->gm6020.angle -= GIMBAL_YAW_ZERO_OFFSET_DEG;  //359.833344f; 
    if (gm6020->gm6020.angle <= 0)
        gm6020->gm6020.angle += 360.0f;
    else if (gm6020->gm6020.angle > 360.0f)
        gm6020->gm6020.angle -= 360.0f;
    gm6020->gm6020.speed = (int16_t)(CAN_RX_BUF[2] << 8 | CAN_RX_BUF[3]);
    gm6020->gm6020.current = (int16_t)(CAN_RX_BUF[4] << 8 | CAN_RX_BUF[5]);
    gm6020->gm6020.temperature = (uint8_t)CAN_RX_BUF[6];
    return true;
}