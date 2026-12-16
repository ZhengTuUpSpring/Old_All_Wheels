#include "RingBuffer.h"

Rb_Status_t RingBuffer_Init(RingBuffer_t *rb, uint8_t *buffer, uint16_t buffer_size)
{
    if (rb == NULL || buffer == NULL || buffer_size == 0)
        return RB_ERROR;
    rb->pbuffer = buffer;
    rb->buffer_size = buffer_size;
    rb->head = 0;
    rb->tail = 0;
    rb->recv_size = 0;
    return RB_OK;
}

Rb_Status_t Rb_PushFromCallback(RingBuffer_t *rb, uint16_t currentPos)
{
    if (rb == NULL || currentPos > rb->buffer_size)
    {
        return RB_ERROR;
    }

    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    uint16_t oldPos = rb->tail;
    rb->tail = currentPos;

    uint16_t bytesWritten = currentPos >= oldPos ? currentPos - oldPos : rb->buffer_size - oldPos + currentPos;

    if (bytesWritten + rb->recv_size > rb->buffer_size)
    {
        uint16_t overwrittenBytes = (bytesWritten + rb->recv_size) - rb->buffer_size;
        rb->head = (rb->head + overwrittenBytes) & (rb->buffer_size - 1);
        rb->recv_size = rb->buffer_size;
        __set_PRIMASK(primask);
        return RB_FULL;
    }
    else
    {
        rb->recv_size += bytesWritten;
        __set_PRIMASK(primask);
        return RB_OK;
    }
}

Rb_Status_t Rb_Location(RingBuffer_t *rb, uint8_t *data, uint8_t length)
{
    if (rb == NULL || data == NULL || length == 0)
    {
        return RB_ERROR;
    }

    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    uint16_t head_snap = rb->head;
    uint16_t size_snap = rb->recv_size;
    __set_PRIMASK(primask);

    if (length > size_snap)
    {
        return RB_ERROR;
    }

    // 在环形缓冲区中搜索，考虑跨边界情况
    for (uint16_t offset = 0; offset <= size_snap - length; offset++)
    {
        bool found = true;

        // 比较每个字节
        for (uint8_t i = 0; i < length; i++)
        {
            uint16_t index = (head_snap + offset + i) & (rb->buffer_size - 1);
            if (rb->pbuffer[index] != data[i])
            {
                found = false;
                break;
            }
        }
        if (found)
        {
            // 找到匹配，在临界区内原子更新 head 与 recv_size
            primask = __get_PRIMASK();
            __disable_irq();
            if (rb->head == head_snap && rb->recv_size >= offset)
            {
                rb->head = (rb->head + offset) & (rb->buffer_size - 1);
                rb->recv_size -= offset;
                __set_PRIMASK(primask);
                return RB_OK;
            }
            __set_PRIMASK(primask);
            return RB_ERROR;
        }
    }
    // 没找到：丢弃已确认不含帧头的字节，保留末尾 (length - 1) 字节防止跨包帧头被截断
    uint16_t discard = size_snap - (length - 1);
    primask = __get_PRIMASK();
    __disable_irq();
    if (rb->head == head_snap && rb->recv_size >= discard)
    {
        rb->head = (rb->head + discard) & (rb->buffer_size - 1);
        rb->recv_size -= discard;
    }
    __set_PRIMASK(primask);
    return RB_EMPTY;
}

Rb_Status_t Rb_Take(RingBuffer_t *rb, uint8_t *data, uint16_t length)
{
    if (rb == NULL || data == NULL || length == 0)
    {
        return RB_ERROR;
    }

    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    if (rb->recv_size == 0)
    {
        __set_PRIMASK(primask);
        return RB_EMPTY;
    }
    if (length > rb->recv_size)
    {
        __set_PRIMASK(primask);
        return RB_LEN_LESS;
    }

    // 读取数据，处理可能的回绕
    uint16_t SpaceToBufferEnd = rb->buffer_size - rb->head;
    if (length <= SpaceToBufferEnd)
    {
        memcpy(data, rb->pbuffer + rb->head, length);
        rb->head += length;
        if (rb->head == rb->buffer_size)
        {
            rb->head = 0;
        }
    }
    else
    {
        uint16_t firstlen = SpaceToBufferEnd;
        uint16_t secondlen = length - firstlen;

        memcpy(data, rb->pbuffer + rb->head, firstlen);
        memcpy(data + firstlen, rb->pbuffer, secondlen);
        rb->head = secondlen;
    }
    rb->recv_size -= length;
    __set_PRIMASK(primask);
    return RB_OK;
}

Rb_Status_t Rb_Peek(RingBuffer_t *rb, uint8_t *data, uint16_t offset, uint16_t length)
{
    if (rb == NULL || data == NULL || length == 0)
    {
        return RB_ERROR;
    }
    if (offset + length > rb->recv_size)
    {
        return RB_PEEK_LEN_ERROR;
    }

    uint16_t ReadIdx = rb->head + offset & (rb->buffer_size - 1);
    uint16_t SpaceToBufferEnd = rb->buffer_size - ReadIdx;

    if (length <= SpaceToBufferEnd)
    {
        memcpy(data, rb->pbuffer + ReadIdx, length);
    }
    else
    {
        uint16_t firstlen = SpaceToBufferEnd;
        uint16_t secondlen = length - firstlen;

        memcpy(data, rb->pbuffer + ReadIdx, firstlen);   // 读取第一部分
        memcpy(data + firstlen, rb->pbuffer, secondlen); // 读取第二部分
    }
    return RB_OK;
}

Rb_Status_t Rb_Reset(RingBuffer_t *rb)
{
    if (rb == NULL)
    {
        return RB_ERROR;
    }
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    rb->head = 0;
    rb->tail = 0;
    rb->recv_size = 0;
    __set_PRIMASK(primask);
    return RB_OK;
}
