#ifndef REMOTE_H
#define REMOTE_H

#include "usart.h"
#include "stdbool.h"
#include "stdint.h"

#define DR16_FRAME_LEN      18U
#define DR16_RX_BUF_LEN     36U
#define DR16_CH_OFFSET      1024
#define DR16_CH_MAX_ABS     660

/* DT7 三档拨杆物理位置编码 (DBUS 协议标准值) */
#define DR16_SW_UP          1U
#define DR16_SW_DOWN        2U
#define DR16_SW_MID         3U

extern UART_HandleTypeDef huart3;
extern DMA_HandleTypeDef hdma_usart3_rx;

typedef struct
{
    int16_t ch0; /* 右摇杆X轴 (-660 ~ 660, 右正左负) */
    int16_t ch1; /* 右摇杆Y轴 (-660 ~ 660, 上正下负) */
    int16_t ch2; /* 左摇杆X轴 (-660 ~ 660, 右正左负) */
    int16_t ch3; /* 左摇杆Y轴 (-660 ~ 660, 上正下负) */
    int16_t ch4; /* 左上滚轮  (-660 ~ 660)           */
    uint8_t s1;  /* 左侧拨杆  (1:上, 3:中, 2:下)     */
    uint8_t s2;  /* 右侧拨杆  (1:上, 3:中, 2:下)     */
} Remote_Channel;

extern uint8_t Remote_Data[DR16_RX_BUF_LEN];
extern Remote_Channel RC;

void Remote_Clear(Remote_Channel *rc);
void Remote_Init(Remote_Channel *rc);
void Remote_Restart_DMA(void);
bool Remote_Data_Resolving(Remote_Channel *rc, const uint8_t *buf, uint16_t size);

/* 单帧 8 字节 CAN2 紧凑编解码 (ch0..ch4 + s1 + s2 + 4bit seq + 1bit valid) */
void Remote_Pack_CAN(const Remote_Channel *rc, uint8_t seq, bool valid, uint8_t out_buf[8]);
bool Remote_Unpack_CAN(const uint8_t in_buf[8], Remote_Channel *rc, uint8_t *seq_out, bool *valid_out);

#endif
