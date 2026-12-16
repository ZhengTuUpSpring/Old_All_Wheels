#include "Hipnuc.h"
#include "math.h"

#define IMU_BUFFER_SIZE 82
#define HIPNUC_FRAME_HEAD_SIZE 2
uint8_t Hipnuc_Frame_Head[HIPNUC_FRAME_HEAD_SIZE] = {0x5A, 0xA5};

extern osThreadId_t HipnucTaskHandle;

HIPNUC_STATE_t Hipnuc_Init(Hipnuc_Handle_t *hph, UART_HandleTypeDef *huart, osThreadId_t task_handle,
                           uint8_t *buffer, uint16_t buffer_size)
{
    if (hph == NULL || RingBuffer_Init(&hph->rb, buffer, buffer_size) != RB_OK || huart == NULL || task_handle == NULL)
        return HIPNUC_HANDLE_ERR;

    hph->huart = huart;
    hph->task_handle = task_handle;

    hph->hp.acc[0] = 0;
    hph->hp.acc[1] = 0;
    hph->hp.acc[2] = 0;
    hph->hp.gyr[0] = 0;
    hph->hp.gyr[1] = 0;
    hph->hp.gyr[2] = 0;
    hph->hp.mag[0] = 0;
    hph->hp.mag[1] = 0;
    hph->hp.mag[2] = 0;
    hph->hp.quat[0] = 0;
    hph->hp.quat[1] = 0;
    hph->hp.quat[2] = 0;
    hph->hp.quat[3] = 0;
    hph->hp.pressure = 0;
    hph->hp.timestamp = 0;
    hph->hp.roll = 0;
    hph->hp.pitch = 0;
    hph->hp.yaw = 0;

    hph->online = false;
    hph->need_restart = 0U;
    hph->last_dma_status = 0U;
    hph->rx_cnt = 0U;
    hph->crc_err_cnt = 0U;
    hph->uart_err_cnt = 0U;
    hph->uart_recover_cnt = 0U;
    hph->last_rx_ms = 0U;
    hph->rx_hz = 0U;
    hph->_hz_tick_ms = HAL_GetTick();
    hph->_win_cnt = 0U;
    hph->_last_recover_ms = hph->_hz_tick_ms;

    HAL_UARTEx_ReceiveToIdle_DMA(huart, hph->rb.pbuffer, hph->rb.buffer_size);
    return HIPNUC_OK;
}

void Hipnuc_Restart_DMA(Hipnuc_Handle_t *hph)
{
    if (hph == NULL || hph->huart == NULL || hph->rb.pbuffer == NULL)
        return;

    HAL_UART_AbortReceive(hph->huart);
    /* HAL_UART_AbortReceive 在 CR3_DMAR 已被清零时会跳过 HAL_DMA_Abort，
       此处强制中止并解锁 DMA 与 UART，防止 hdmarx 永远卡在 HAL_BUSY 导致串口彻底死锁 */
    if (hph->huart->hdmarx != NULL)
    {
        HAL_DMA_Abort(hph->huart->hdmarx);
        __HAL_UNLOCK(hph->huart->hdmarx);
        hph->huart->hdmarx->State = HAL_DMA_STATE_READY;
    }
    __HAL_UNLOCK(hph->huart);
    hph->huart->RxState = HAL_UART_STATE_READY;
    hph->huart->ErrorCode = HAL_UART_ERROR_NONE;

    __HAL_UART_CLEAR_OREFLAG(hph->huart);
    __HAL_UART_CLEAR_FEFLAG(hph->huart);
    __HAL_UART_CLEAR_NEFLAG(hph->huart);
    __HAL_UART_CLEAR_PEFLAG(hph->huart);
    __HAL_UART_CLEAR_IDLEFLAG(hph->huart);
    (void)hph->huart->Instance->SR;
    (void)hph->huart->Instance->DR;

    Rb_Reset(&hph->rb);
    hph->last_dma_status = (uint8_t)HAL_UARTEx_ReceiveToIdle_DMA(hph->huart, hph->rb.pbuffer, hph->rb.buffer_size);
}

void Hipnuc_OnUartErrFromISR(Hipnuc_Handle_t *hph)
{
    if (hph == NULL)
        return;
    hph->uart_err_cnt++;
    /* 避免在 UART 错误中断内部直接调阻塞式 Abort/Restart 引发 HAL 锁死，
       改为置位标志并唤醒 HipnucTask 在任务上下文安全重启 DMA */
    hph->need_restart = 1U;
    if (hph->task_handle != NULL)
    {
        BaseType_t xHigherPriorityTaskWoken = pdFALSE;
        xTaskNotifyFromISR(hph->task_handle, 0, eNoAction, &xHigherPriorityTaskWoken);
        if (xHigherPriorityTaskWoken != pdFALSE)
        {
            portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
        }
    }
}

void Hipnuc_UpdateStatus(Hipnuc_Handle_t *hph)
{
    if (hph == NULL)
        return;

    uint32_t now = HAL_GetTick();

    /* ISR 报错请求重启 或 DMA 异常停止时，在任务上下文立即安全重启 */
    if (hph->need_restart != 0U || (hph->huart != NULL && hph->huart->RxState == HAL_UART_STATE_READY))
    {
        hph->need_restart = 0U;
        Hipnuc_Restart_DMA(hph);
        hph->uart_recover_cnt++;
        hph->_last_recover_ms = now;
    }

    bool is_online = (hph->rx_cnt > 0U) && ((now - hph->last_rx_ms) <= HIPNUC_TIMEOUT_MS);
    hph->online = is_online;

    /* 若长时间收不到有效帧，每 200ms 主动复位一次串口 DMA 尝试自恢复 */
    if (!is_online && ((now - hph->_last_recover_ms) >= 200U))
    {
        hph->_last_recover_ms = now;
        Hipnuc_Restart_DMA(hph);
        hph->uart_recover_cnt++;
    }

    if ((now - hph->_hz_tick_ms) >= 1000U)
    {
        hph->_hz_tick_ms = now;
        hph->rx_hz = is_online ? (uint16_t)hph->_win_cnt : 0U;
        hph->_win_cnt = 0U;
    }
}

static void crc16_update(uint16_t *currectCrc, const uint8_t *src, uint32_t lengthInBytes)
{
    uint32_t crc = *currectCrc;
    uint32_t j;
    for (j = 0; j < lengthInBytes; ++j)
    {
        uint32_t i;
        uint32_t byte = src[j];

        crc ^= byte << 8;

        for (i = 0; i < 8; ++i)
        {
            uint32_t temp = crc << 1;
            if (crc & 0x8000)
            {
                temp ^= 0x1021;
            }
            crc = temp;
        }
    }
    *currectCrc = crc;
}

static void osTaskNotifyFromISR(TaskHandle_t task_handle)
{
    if (task_handle == NULL)
        return;
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    xTaskNotifyFromISR(task_handle,
                       0,
                       eNoAction,
                       &xHigherPriorityTaskWoken);

    if (xHigherPriorityTaskWoken != pdFALSE)
    {
        portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
    }
}

HIPNUC_STATE_t Hipnuc_Event_Callback(Hipnuc_Handle_t *hph, uint16_t Size)
{
    if (Rb_PushFromCallback(&hph->rb, Size) != RB_ERROR)
    {
        osTaskNotifyFromISR(hph->task_handle);
        return HIPNUC_OK;
    }
    else
        return HIPNUC_HANDLE_ERR;
}

HIPNUC_STATE_t Hipnuc_Resolving(Hipnuc_Handle_t *hph)
{
    if (hph == NULL)
        return HIPNUC_HANDLE_ERR;
    if (Rb_Location(&hph->rb, Hipnuc_Frame_Head, HIPNUC_FRAME_HEAD_SIZE) != RB_OK)
    {
        return HIPNUC_PACKET_NOTFIND_FRAME_HEADER;
    }

    if (hph->rb.recv_size < HIPNUC_PACKET_SIZE)
    {
        return HIPNUC_PACKEY_LESS;
    }

    uint8_t packet[HIPNUC_PACKET_SIZE];

    if (Rb_Take(&hph->rb, packet, HIPNUC_PACKET_SIZE) != RB_OK)
    {
        return HIPNUC_PACKEY_LESS;
    }

    uint16_t crc_val = 0;

    crc16_update(&crc_val, packet, 4);

    crc16_update(&crc_val, packet + 6, HIPNUC_DATA_SIZE);

    if (crc_val == (uint16_t)(packet[4] | (packet[5] << 8)))
    {
        float roll = 0.0f, pitch = 0.0f, yaw = 0.0f;
        float gyr0 = 0.0f, gyr1 = 0.0f, gyr2 = 0.0f;
        memcpy(&gyr0, packet + 30, sizeof(float));
        memcpy(&gyr1, packet + 34, sizeof(float));
        memcpy(&gyr2, packet + 38, sizeof(float));
        memcpy(&roll, packet + 54, sizeof(float));
        memcpy(&pitch, packet + 58, sizeof(float));
        memcpy(&yaw, packet + 62, sizeof(float));

        if (isfinite(roll) && isfinite(pitch) && isfinite(yaw) &&
            yaw >= -361.0f && yaw <= 361.0f)
        {
            taskENTER_CRITICAL();
            if (isfinite(gyr0) && isfinite(gyr1) && isfinite(gyr2))
            {
                hph->hp.gyr[0] = gyr0;
                hph->hp.gyr[1] = gyr1;
                hph->hp.gyr[2] = gyr2;
            }
            hph->hp.roll = roll;
            hph->hp.pitch = pitch;
            hph->hp.yaw = yaw;
            taskEXIT_CRITICAL();

            hph->last_rx_ms = HAL_GetTick();
            hph->rx_cnt++;
            hph->_win_cnt++;
            hph->online = true;
        }
        else
        {
            hph->crc_err_cnt++;
            return HIPNUC_CRC_ERROR;
        }
    }
    else
    {
        hph->crc_err_cnt++;
        return HIPNUC_CRC_ERROR;
    }
    return HIPNUC_OK;
}
