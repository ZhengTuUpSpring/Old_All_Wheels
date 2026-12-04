#ifndef REMOTE_H
#define REMOTE_H

#include "usart.h"
#include "stdbool.h"

extern UART_HandleTypeDef huart3;
extern DMA_HandleTypeDef hdma_usart3_rx;
extern uint8_t Remote_Data[36];

typedef struct
{
    int16_t ch0; /*右摇杆水平：向右为正*/
    int16_t ch1; /*右摇杆竖直：向上为正*/
    int16_t ch2; /*左摇杆竖直：向上为正*/
    int16_t ch3; /*左摇杆水平：向右为正*/
    int16_t ch4; /*滚轮*/
    uint8_t s1;  /*右侧三位拨杆：上=1 中=3 下=2*/
    uint8_t s2;  /*左侧三位拨杆：上=1 中=3 下=2*/
} Remote_Channel;

extern uint8_t Remote_Data[36];
extern Remote_Channel RC;
extern volatile uint32_t Remote_LastTick;

void Remote_Init(Remote_Channel *rc);
void Remote_Data_Resolving(Remote_Channel *rc, const uint8_t *Remote_Data);
bool Remote_IsOnline(void);
#endif