#include "Auto_Launch.h"
#include "main.h"

bool Auto_Launch_Init(Auto_Launch_t *Auto)
{
    if (!Auto)
        return false;
    Auto->Yaw = 0.0f;
    Auto->Pitch = 0.0f;
    Auto->flag = 0;
    Auto->shoot = 0;
    Auto->online = false;
    Auto->rx_cnt = 0U;
    Auto->last_rx_ms = 0U;
    Auto->age_ms = 0U;
    Auto->timeout_cnt = 0U;
    return true;
}

bool Recv_Auto_Message(Auto_Launch_t *Auto, uint8_t *buf)
{
    if (!Auto || !buf)
        return false;
    Auto->Yaw = (int16_t)(buf[0] << 8 | buf[1]) * 0.10f;
    Auto->Pitch = (int16_t)(buf[2] << 8 | buf[3]) * 0.02f;
    Auto->flag = (int16_t)(buf[4] << 8 | buf[5]);
    Auto->shoot = (int16_t)(buf[6] << 8 | buf[7]);
    Auto->last_rx_ms = HAL_GetTick();
    Auto->rx_cnt++;
    Auto->online = true;
    return true;
}

void Auto_Launch_CheckTimeout(Auto_Launch_t *Auto)
{
    if (!Auto)
        return;

    if (Auto->rx_cnt == 0U)
    {
        Auto->online = false;
        Auto->age_ms = 0U;
        return;
    }

    uint32_t now = HAL_GetTick();
    uint32_t age = now - Auto->last_rx_ms;
    Auto->age_ms = age;

    if (age > AUTO_LAUNCH_TIMEOUT_MS)
    {
        uint32_t primask = __get_PRIMASK();
        __disable_irq();
        /* 二次确认防止刚在 ISR 收到新帧被误清 */
        if ((HAL_GetTick() - Auto->last_rx_ms) > AUTO_LAUNCH_TIMEOUT_MS)
        {
            if (Auto->online)
            {
                Auto->timeout_cnt++;
            }
            Auto->online = false;
            Auto->Yaw = 0.0f;
            Auto->Pitch = 0.0f;
            Auto->flag = 0;
            Auto->shoot = 0;
        }
        __set_PRIMASK(primask);
    }
    else
    {
        Auto->online = true;
    }
}
