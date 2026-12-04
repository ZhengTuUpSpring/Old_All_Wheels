#include "Hipnuc.h"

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
    HAL_UARTEx_ReceiveToIdle_DMA(huart, hph->rb.pbuffer, hph->rb.buffer_size);
    return HIPNUC_OK;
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

    Rb_Take(&hph->rb, packet, HIPNUC_PACKET_SIZE);

    uint16_t crc_val = 0;

    crc16_update(&crc_val, packet, 4);

    crc16_update(&crc_val, packet + 6, HIPNUC_DATA_SIZE);

    if (crc_val == (packet[4] | packet[5] << 8))
    {
        memcpy(&(hph->hp.roll), packet + 54, sizeof(float));
        memcpy(&(hph->hp.pitch), packet + 58, sizeof(float));
        memcpy(&(hph->hp.yaw), packet + 62, sizeof(float));
        //		SendHipnucDataInstruction(packet + 54);
    }
    else
    {
        return HIPNUC_CRC_ERROR;
    }
    return HIPNUC_OK;
}
