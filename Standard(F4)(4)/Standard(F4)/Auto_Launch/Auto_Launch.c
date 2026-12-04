#include "Auto_Launch.h"

bool Auto_Launch_Init(Auto_Launch_t *Auto)
{
    if (!Auto)
        return false;
    Auto->Yaw = 0.0f;
    Auto->Pitch = 0.0f;
    Auto->flag = false;
    Auto->shoot = false;
    return true;
}

bool Recv_Auto_Message(Auto_Launch_t *Auto, uint8_t *buf)
{
    if (!Auto || !buf)
        return false;
    Auto->Yaw = (int16_t)(buf[0] << 8 | buf[1]) * 0.10;
    Auto->Pitch = (int16_t)(buf[2] << 8 | buf[3]) * 0.02;
    Auto->flag = buf[4] << 8 | buf[5];
    Auto->shoot = buf[6] << 8 | buf[7];
    return true;
}
