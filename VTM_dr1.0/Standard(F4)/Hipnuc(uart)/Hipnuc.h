#ifndef HIPNUC14_H
#define HIPNUC14_H

#include "stdint.h"
#include "usart.h"
#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_os.h"
#include "RingBuffer.h"

#define HIPNNUC_BUFFER_SIZE 512
#define HIPNUC_PACKET_SIZE  82
#define HIPNUC_DATA_SIZE    76
#define HIPNUC_TIMEOUT_MS   150U

typedef enum {
    HIPNUC_OK                          = 0,
    HIPNUC_HANDLE_ERR                  = 1,
    HIPNUC_PACKET_NOTFIND_FRAME_HEADER = 2,
    HIPNUC_PACKEY_LESS                 = 3,
    HIPNUC_CRC_ERROR                   = 4
} HIPNUC_STATE_t;

typedef struct
{
    float acc[3];       /* Acceleration          */
    float gyr[3];       /* Angular velocity      */
    float mag[3];       /* Magnetic field        */
    float quat[4];      /* Attitude: quaternion  */
    float pressure;     /* Air pressure          */
    uint32_t timestamp; /* Timestamp             */
    float roll;
    float pitch;
    float yaw;
} Hipnuc_data_t;

typedef struct
{
    RingBuffer_t rb;
    Hipnuc_data_t hp;
    UART_HandleTypeDef *huart;
    osThreadId_t task_handle;
    volatile bool online;
    volatile uint8_t need_restart;
    volatile uint8_t last_dma_status;
    volatile uint32_t rx_cnt;
    volatile uint32_t crc_err_cnt;
    volatile uint32_t uart_err_cnt;
    volatile uint32_t uart_recover_cnt;
    volatile uint32_t last_rx_ms;
    uint16_t rx_hz;
    uint32_t _hz_tick_ms;
    uint32_t _win_cnt;
    uint32_t _last_recover_ms;
} Hipnuc_Handle_t;

HIPNUC_STATE_t Hipnuc_Init(Hipnuc_Handle_t *hph, UART_HandleTypeDef *huart, osThreadId_t task_handle,
                           uint8_t *buffer, uint16_t buffer_size);
HIPNUC_STATE_t Hipnuc_Event_Callback(Hipnuc_Handle_t *hph, uint16_t Size);
HIPNUC_STATE_t Hipnuc_Resolving(Hipnuc_Handle_t *imu);
void Hipnuc_Restart_DMA(Hipnuc_Handle_t *hph);
void Hipnuc_OnUartErrFromISR(Hipnuc_Handle_t *hph);
void Hipnuc_UpdateStatus(Hipnuc_Handle_t *hph);

#endif