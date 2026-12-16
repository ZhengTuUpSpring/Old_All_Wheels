#ifndef RINGBUFFER_H
#define RINGBUFFER_H

#include "main.h"
#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_os.h"
#include <stdbool.h>
#include <string.h>

typedef enum {
    RB_OK             = 0,
    RB_ERROR          = 1,
    RB_FULL           = 2,
    RB_EMPTY          = 3,
    RB_LEN_LESS       = 4,
    RB_PEEK_LEN_ERROR = 5
} Rb_Status_t;

typedef struct
{
    uint8_t *pbuffer;
    uint16_t buffer_size;
    volatile uint16_t head;
    volatile uint16_t tail;
    volatile uint16_t recv_size;
} RingBuffer_t;

Rb_Status_t RingBuffer_Init(RingBuffer_t *rb, uint8_t *buffer, uint16_t buffer_size);
Rb_Status_t Rb_PushFromCallback(RingBuffer_t *rb, uint16_t currentPos);
Rb_Status_t Rb_Location(RingBuffer_t *rb, uint8_t *data, uint8_t length);
Rb_Status_t Rb_Take(RingBuffer_t *rb, uint8_t *data, uint16_t length);
Rb_Status_t Rb_Peek(RingBuffer_t *rb, uint8_t *data, uint16_t offset, uint16_t length);
Rb_Status_t Rb_Reset(RingBuffer_t *rb);

#endif