#include "BspM3508.h"
#include "stdarg.h"

bool M3508_SinRing_Init(M3508_SinRing_t *m3508_handle, float pid[5], Pid_Mode pidmode)
{
    if (m3508_handle == NULL || pid == NULL)
        return false;
    Pid_Handle_Init(&m3508_handle->pid, pid, pidmode);
    m3508_handle->m3508.Pre_Angle = 0;
    m3508_handle->m3508.Last_Angle = 0;
    m3508_handle->m3508.Angle = 0;
    m3508_handle->m3508.Velocity = 0;
    m3508_handle->m3508.Current = 0;
    m3508_handle->m3508.Temperature = 0;
    return true;
}

bool M3508_DouRing_Init(M3508_DouRing_t *m3508_handle, float ipid[5], float epid[5], Pid_Mode ipidmode, Pid_Mode epidmode)
{
    if (m3508_handle == NULL || ipid == NULL || epid == NULL)
        return false;
    Pid_Handle_Init(&m3508_handle->inspid, ipid, ipidmode);
    Pid_Handle_Init(&m3508_handle->extpid, epid, epidmode);
    m3508_handle->m3508.Pre_Angle = 0;
    m3508_handle->m3508.Last_Angle = 0;
    m3508_handle->m3508.Angle = 0;
    m3508_handle->m3508.Velocity = 0;
    m3508_handle->m3508.Current = 0;
    m3508_handle->m3508.Temperature = 0;
    return true;
}

bool M3508_Data_Resolving(M3508_t *m3508, const uint8_t *CAN_RX_BUF)
{
    if (m3508 == NULL || CAN_RX_BUF == NULL)
        return false;
    int16_t delta = 0;
    m3508->Pre_Angle = (int16_t)(CAN_RX_BUF[0] << 8 | CAN_RX_BUF[1]);
    m3508->Velocity = (int16_t)(CAN_RX_BUF[2] << 8 | CAN_RX_BUF[3]);
    m3508->Current = (int16_t)(CAN_RX_BUF[4] << 8 | CAN_RX_BUF[5]);
    m3508->Temperature = (int8_t)CAN_RX_BUF[6];
    delta = m3508->Pre_Angle - m3508->Last_Angle;
    if (delta > 4096)
        delta -= 8192;
    else if (delta < -4096)
        delta += 8192;
    m3508->Angle += delta;
    m3508->Last_Angle = m3508->Pre_Angle;
    return true;
}
