/**
  ****************************(C) COPYRIGHT 2025 征途****************************
  * @file       Remote.c/h
  * @brief      DR16/DT7 DBUS 遥控器接收、严格校验、热插拔恢复及 CAN2 编解码
  ****************************(C) COPYRIGHT 2025 征途****************************
  */

#include "Remote.h"
#include "string.h"

Remote_Channel RC;
uint8_t Remote_Data[DR16_RX_BUF_LEN] = {0};

static inline bool dr16_ch_valid(int16_t v)
{
    return (v >= -DR16_CH_MAX_ABS) && (v <= DR16_CH_MAX_ABS);
}

static inline bool dr16_sw_valid(uint8_t sw)
{
    return (sw == DR16_SW_UP) || (sw == DR16_SW_MID) || (sw == DR16_SW_DOWN);
}

void Remote_Clear(Remote_Channel *rc)
{
    if (rc == NULL)
    {
        return;
    }
    rc->ch0 = 0;
    rc->ch1 = 0;
    rc->ch2 = 0;
    rc->ch3 = 0;
    rc->ch4 = 0;
    rc->s1  = 0;
    rc->s2  = 0;
}

void Remote_Restart_DMA(void)
{
    HAL_UART_AbortReceive(&huart3);
    __HAL_UART_CLEAR_OREFLAG(&huart3);
    __HAL_UART_CLEAR_FEFLAG(&huart3);
    __HAL_UART_CLEAR_NEFLAG(&huart3);
    __HAL_UART_CLEAR_PEFLAG(&huart3);
    __HAL_UART_CLEAR_IDLEFLAG(&huart3);
    HAL_UARTEx_ReceiveToIdle_DMA(&huart3, Remote_Data, DR16_RX_BUF_LEN);
    __HAL_DMA_DISABLE_IT(&hdma_usart3_rx, DMA_IT_HT);
}

void Remote_Init(Remote_Channel *rc)
{
    Remote_Clear(rc);
    memset(Remote_Data, 0, sizeof(Remote_Data));
    HAL_UARTEx_ReceiveToIdle_DMA(&huart3, Remote_Data, DR16_RX_BUF_LEN);
    __HAL_DMA_DISABLE_IT(&hdma_usart3_rx, DMA_IT_HT);
}

bool Remote_Data_Resolving(Remote_Channel *rc, const uint8_t *buf, uint16_t size)
{
    if (rc == NULL || buf == NULL || size != DR16_FRAME_LEN)
    {
        return false;
    }

    int16_t ch0 = (int16_t)(((uint16_t)buf[0] | ((uint16_t)buf[1] << 8)) & 0x07FFU) - DR16_CH_OFFSET;
    int16_t ch1 = (int16_t)((((uint16_t)buf[1] >> 3) | ((uint16_t)buf[2] << 5)) & 0x07FFU) - DR16_CH_OFFSET;
    int16_t ch2 = (int16_t)((((uint16_t)buf[2] >> 6) | ((uint16_t)buf[3] << 2) | ((uint16_t)buf[4] << 10)) & 0x07FFU) - DR16_CH_OFFSET;
    int16_t ch3 = (int16_t)((((uint16_t)buf[4] >> 1) | ((uint16_t)buf[5] << 7)) & 0x07FFU) - DR16_CH_OFFSET;
    int16_t ch4 = -((int16_t)(((uint16_t)buf[16] | ((uint16_t)buf[17] << 8)) & 0x07FFU) - DR16_CH_OFFSET);

    /* DBUS byte[5]: bit[7:6]=左拨杆(s1), bit[5:4]=右拨杆(s2) */
    uint8_t s1 = (uint8_t)((buf[5] >> 6) & 0x03U);
    uint8_t s2 = (uint8_t)((buf[5] >> 4) & 0x03U);

    if (!dr16_ch_valid(ch0) || !dr16_ch_valid(ch1) || !dr16_ch_valid(ch2) ||
        !dr16_ch_valid(ch3) || !dr16_ch_valid(ch4) ||
        !dr16_sw_valid(s1)  || !dr16_sw_valid(s2))
    {
        return false;
    }

    rc->ch0 = ch0;
    rc->ch1 = ch1;
    rc->ch2 = ch2;
    rc->ch3 = ch3;
    rc->ch4 = ch4;
    rc->s1  = s1;
    rc->s2  = s2;
    return true;
}

void Remote_Pack_CAN(const Remote_Channel *rc, uint8_t seq, bool valid, uint8_t out_buf[8])
{
    if (out_buf == NULL)
    {
        return;
    }

    uint16_t c0 = DR16_CH_OFFSET;
    uint16_t c1 = DR16_CH_OFFSET;
    uint16_t c2 = DR16_CH_OFFSET;
    uint16_t c3 = DR16_CH_OFFSET;
    uint16_t c4 = DR16_CH_OFFSET;
    uint8_t  sl = 0;
    uint8_t  sr = 0;

    if (rc != NULL && valid)
    {
        c0 = (uint16_t)(rc->ch0 + DR16_CH_OFFSET) & 0x07FFU;
        c1 = (uint16_t)(rc->ch1 + DR16_CH_OFFSET) & 0x07FFU;
        c2 = (uint16_t)(rc->ch2 + DR16_CH_OFFSET) & 0x07FFU;
        c3 = (uint16_t)(rc->ch3 + DR16_CH_OFFSET) & 0x07FFU;
        c4 = (uint16_t)(rc->ch4 + DR16_CH_OFFSET) & 0x07FFU;
        sl = rc->s1 & 0x03U;
        sr = rc->s2 & 0x03U;
    }

    out_buf[0] = (uint8_t)(c0 & 0xFFU);
    out_buf[1] = (uint8_t)(((c0 >> 8) & 0x07U) | ((c1 & 0x1FU) << 3));
    out_buf[2] = (uint8_t)(((c1 >> 5) & 0x3FU) | ((c2 & 0x03U) << 6));
    out_buf[3] = (uint8_t)((c2 >> 2) & 0xFFU);
    out_buf[4] = (uint8_t)(((c2 >> 10) & 0x01U) | ((c3 & 0x7FU) << 1));
    out_buf[5] = (uint8_t)(((c3 >> 7) & 0x0FU) | ((sr & 0x03U) << 4) | ((sl & 0x03U) << 6));
    out_buf[6] = (uint8_t)(c4 & 0xFFU);
    out_buf[7] = (uint8_t)(((c4 >> 8) & 0x07U) | ((seq & 0x0FU) << 3) | ((valid ? 1U : 0U) << 7));
}

bool Remote_Unpack_CAN(const uint8_t in_buf[8], Remote_Channel *rc, uint8_t *seq_out, bool *valid_out)
{
    if (in_buf == NULL || rc == NULL)
    {
        return false;
    }

    uint8_t seq   = (uint8_t)((in_buf[7] >> 3) & 0x0FU);
    bool    valid = ((in_buf[7] >> 7) & 0x01U) != 0U;

    if (seq_out != NULL)
    {
        *seq_out = seq;
    }
    if (valid_out != NULL)
    {
        *valid_out = valid;
    }

    if (!valid)
    {
        Remote_Clear(rc);
        return true;
    }

    int16_t ch0 = (int16_t)(((uint16_t)in_buf[0] | ((uint16_t)in_buf[1] << 8)) & 0x07FFU) - DR16_CH_OFFSET;
    int16_t ch1 = (int16_t)((((uint16_t)in_buf[1] >> 3) | ((uint16_t)in_buf[2] << 5)) & 0x07FFU) - DR16_CH_OFFSET;
    int16_t ch2 = (int16_t)((((uint16_t)in_buf[2] >> 6) | ((uint16_t)in_buf[3] << 2) | ((uint16_t)in_buf[4] << 10)) & 0x07FFU) - DR16_CH_OFFSET;
    int16_t ch3 = (int16_t)((((uint16_t)in_buf[4] >> 1) | ((uint16_t)in_buf[5] << 7)) & 0x07FFU) - DR16_CH_OFFSET;
    int16_t ch4 = (int16_t)(((uint16_t)in_buf[6] | (((uint16_t)in_buf[7] & 0x07U) << 8)) & 0x07FFU) - DR16_CH_OFFSET;
    uint8_t sr  = (uint8_t)((in_buf[5] >> 4) & 0x03U);
    uint8_t sl  = (uint8_t)((in_buf[5] >> 6) & 0x03U);

    if (!dr16_ch_valid(ch0) || !dr16_ch_valid(ch1) || !dr16_ch_valid(ch2) ||
        !dr16_ch_valid(ch3) || !dr16_ch_valid(ch4) ||
        !dr16_sw_valid(sl)  || !dr16_sw_valid(sr))
    {
        return false;
    }

    rc->ch0 = ch0;
    rc->ch1 = ch1;
    rc->ch2 = ch2;
    rc->ch3 = ch3;
    rc->ch4 = ch4;
    rc->s1  = sl;
    rc->s2  = sr;
    return true;
}
