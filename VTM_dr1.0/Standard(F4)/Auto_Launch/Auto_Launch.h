#ifndef AUTO_LAUNCH_H
#define AUTO_LAUNCH_H

#include "stdint.h"
#include "stdbool.h"

/* 0x520 自瞄帧离线超时阈值 (ms) */
#define AUTO_LAUNCH_TIMEOUT_MS 200U

typedef struct
{
    float    Yaw;
    float    Pitch;
    int16_t  flag;
    int16_t  shoot;
    bool     online;       /* 0x520 在线状态 (Keil Watch 观测) */
    uint32_t rx_cnt;       /* 0x520 累计收帧数 */
    uint32_t last_rx_ms;   /* 最近一次收帧时刻 (ms) */
    uint32_t age_ms;       /* 距上次收帧耗时 (ms) */
    uint32_t timeout_cnt;  /* 超时清零次数 */
} Auto_Launch_t;

bool Auto_Launch_Init(Auto_Launch_t *Auto);
bool Recv_Auto_Message(Auto_Launch_t *Auto, uint8_t *buf);
void Auto_Launch_CheckTimeout(Auto_Launch_t *Auto);

#endif
