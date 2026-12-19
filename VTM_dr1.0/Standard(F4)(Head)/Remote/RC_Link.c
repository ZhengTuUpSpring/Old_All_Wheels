#include "RC_Link.h"
#include "CanHandler.h"
#include "FreeRTOS.h"
#include "task.h"
#include "string.h"

RC_Link_Handle_t RC_Link;

static inline int16_t apply_deadzone(int16_t val, int16_t dz)
{
    if (val > -dz && val < dz)
    {
        return 0;
    }
    return val;
}

static inline int16_t subtract_zero_and_clamp(int16_t raw, int16_t zero)
{
    int32_t v = (int32_t)raw - (int32_t)zero;
    if (v > DR16_CH_MAX_ABS)
    {
        v = DR16_CH_MAX_ABS;
    }
    else if (v < -DR16_CH_MAX_ABS)
    {
        v = -DR16_CH_MAX_ABS;
    }
    return (int16_t)v;
}

static inline uint8_t map_dr16_left_sw_to_chassis_mode(uint8_t sw_left)
{
    switch (sw_left)
    {
        case DR16_SW_UP:   return 0U; /* 底盘跟随云台 */
        case DR16_SW_MID:  return 1U; /* 底盘分离(滚轮转) */
        case DR16_SW_DOWN: return 2U; /* 小陀螺 */
        default:           return 1U;
    }
}

static inline bool can2_tx_succeeded(CAN_TxState_t st)
{
    return (st == CAN2_TxOK) || (st == CAN2_GetTxMailboxesFreeLevelError);
}

void RC_Link_Init(RC_Link_Handle_t *link)
{
    if (link == NULL)
    {
        return;
    }
    memset(link, 0, sizeof(RC_Link_Handle_t));
    link->active_source    = RC_SOURCE_NONE;
    link->dr16_origin      = DR16_ORIGIN_NONE;
    link->cmd.chassis_mode = 1U;
    link->_hz_tick_ms      = HAL_GetTick();
    link->_uart_check_ms   = link->_hz_tick_ms;
}

void RC_Link_OnDR16UartRxFromISR(RC_Link_Handle_t *link, const uint8_t *buf, uint16_t size)
{
    if (link == NULL)
    {
        return;
    }

    Remote_Channel parsed;
    if (Remote_Data_Resolving(&parsed, buf, size))
    {
        uint32_t now = HAL_GetTick();
        link->_dr16_local     = parsed;
        RC                    = parsed;
        link->_local_last_ms  = now;
        link->_local_tx_pending = 1U;
        link->dr16.uart_rx_cnt++;
        link->_dr16_win_cnt++;
    }
    else
    {
        link->dr16.uart_err_cnt++;
    }
}

void RC_Link_OnDR16UartErrFromISR(RC_Link_Handle_t *link)
{
    if (link != NULL)
    {
        link->dr16.uart_err_cnt++;
        link->dr16.uart_recover_cnt++;
    }
}

void RC_Link_OnDR16CanRxFromISR(RC_Link_Handle_t *link, const uint8_t buf[8])
{
    if (link == NULL || buf == NULL)
    {
        return;
    }

    Remote_Channel parsed;
    uint8_t seq   = 0U;
    bool    valid = false;

    if (!Remote_Unpack_CAN(buf, &parsed, &seq, &valid))
    {
        return;
    }

    link->dr16.can_rx_cnt++;
    if (link->_can_seq_inited)
    {
        uint8_t expected = (uint8_t)((link->dr16.can_last_seq + 1U) & 0x0FU);
        if (seq != expected)
        {
            uint8_t diff = (uint8_t)((seq - expected) & 0x0FU);
            link->dr16.can_lost_cnt += diff;
        }
    }
    else
    {
        link->_can_seq_inited = true;
    }
    link->dr16.can_last_seq = seq;

    if (valid)
    {
        uint32_t now = HAL_GetTick();
        link->_dr16_can         = parsed;
        link->_can_last_ms      = now;
        link->_can_force_offline = 0U;
        /* 若本板未插 DR16，用 CAN 透传数据统计帧率 */
        if (link->dr16.origin != DR16_ORIGIN_LOCAL_UART3)
        {
            link->_dr16_win_cnt++;
        }
    }
    else
    {
        Remote_Clear(&link->_dr16_can);
        link->_can_force_offline = 1U;
    }
}

void RC_Link_OnVTMFrame(RC_Link_Handle_t *link, const VTM_Handle_t *vt, bool can_tx_ok)
{
    if (link == NULL || vt == NULL)
    {
        return;
    }

    uint32_t now = HAL_GetTick();
    link->vtm.last_rx_ms = now;
    link->vtm.rx_cnt++;
    link->_vtm_win_cnt++;
    if (can_tx_ok)
    {
        link->vtm.can_tx_cnt++;
    }
    else
    {
        link->vtm.can_tx_err_cnt++;
    }

    link->vtm.ch0            = vt->data.rc_ch0;
    link->vtm.ch1            = vt->data.rc_ch1;
    link->vtm.ch2            = vt->data.rc_ch2;
    link->vtm.ch3            = vt->data.rc_ch3;
    link->vtm.wheel          = vt->data.rc_pause_button;
    link->vtm.sw             = vt->data.rc_s1;
    link->vtm.trigger        = vt->data.rc_trigger;
    link->vtm.left_key_flag  = vt->data_flag.rc_left_key_flag;
    link->vtm.right_key_flag = vt->data_flag.rc_right_key_flag;
    link->vtm.stop_flag      = vt->data_flag.rc_stop_flag;
}

void RC_Link_OnVTMError(RC_Link_Handle_t *link)
{
    if (link != NULL)
    {
        link->vtm.err_cnt++;
    }
}

static void rc_link_send_dr16_can(RC_Link_Handle_t *link, const Remote_Channel *rc, bool valid)
{
    uint8_t txbuf[8] = {0};
    Remote_Pack_CAN(rc, link->_tx_seq, valid, txbuf);
    link->_tx_seq = (uint8_t)((link->_tx_seq + 1U) & 0x0FU);

    CAN_TxState_t st = SendDR16UpToDownInstruction(txbuf);
    if (can2_tx_succeeded(st))
    {
        link->dr16.can_tx_cnt++;
    }
    else
    {
        link->dr16.can_tx_err_cnt++;
    }
}

void RC_Link_Update(RC_Link_Handle_t *link, VTM_Handle_t *vt, bool auto_shoot, bool heat_limit_flag)
{
    if (link == NULL)
    {
        return;
    }

    uint32_t now = HAL_GetTick();

    /* 1. USART3 热插拔守护: 若 DMA 意外停止则自动重启接收 */
    if ((now - link->_uart_check_ms) >= 50U)
    {
        link->_uart_check_ms = now;
        if (huart3.RxState == HAL_UART_STATE_READY)
        {
            Remote_Restart_DMA();
            link->dr16.uart_recover_cnt++;
        }
    }

    /* 2. 判断本板 USART3 / 对端 CAN2 透传 的 DR16 在线状态 */
    bool local_online = (link->dr16.uart_rx_cnt > 0U) &&
                        ((now - link->_local_last_ms) <= RC_DR16_TIMEOUT_MS);

    bool can_online   = (link->dr16.can_rx_cnt > 0U) &&
                        (link->_can_force_offline == 0U) &&
                        ((now - link->_can_last_ms) <= RC_DR16_TIMEOUT_MS);

    /* 3. 本板直插 DR16 时，在任务上下文经 CAN2 转发至下板 (避免在 ISR 争抢 CAN2 邮箱) */
    if (link->_local_tx_pending != 0U)
    {
        Remote_Channel snap;
        taskENTER_CRITICAL();
        link->_local_tx_pending = 0U;
        snap = link->_dr16_local;
        taskEXIT_CRITICAL();
        rc_link_send_dr16_can(link, &snap, true);
    }

    /* 本板直插 DR16 从在线变为离线时，立即发一帧 valid=0 通知下板无缝切回 VTM */
    if (link->_local_was_online && !local_online)
    {
        taskENTER_CRITICAL();
        Remote_Clear(&link->_dr16_local);
        Remote_Clear(&RC);
        taskEXIT_CRITICAL();
        rc_link_send_dr16_can(link, NULL, false);
    }
    link->_local_was_online = local_online;

    /* 4. 汇总本板 DR16 最终数据与来源 */
    Remote_Channel dr16_active;
    Remote_Clear(&dr16_active);

    if (local_online)
    {
        taskENTER_CRITICAL();
        dr16_active = link->_dr16_local;
        taskEXIT_CRITICAL();
        link->dr16.online     = true;
        link->dr16.origin     = DR16_ORIGIN_LOCAL_UART3;
        link->dr16.last_rx_ms = link->_local_last_ms;
        link->dr16.age_ms     = now - link->_local_last_ms;
    }
    else if (can_online)
    {
        taskENTER_CRITICAL();
        dr16_active = link->_dr16_can;
        taskEXIT_CRITICAL();
        RC                    = dr16_active;
        link->dr16.online     = true;
        link->dr16.origin     = DR16_ORIGIN_CAN2_RELAY;
        link->dr16.last_rx_ms = link->_can_last_ms;
        link->dr16.age_ms     = now - link->_can_last_ms;
    }
    else
    {
        link->dr16.online = false;
        link->dr16.origin = DR16_ORIGIN_NONE;
        link->dr16.rx_hz  = 0U;
        link->dr16.age_ms = (link->dr16.last_rx_ms > 0U) ? (now - link->dr16.last_rx_ms) : 0U;
        taskENTER_CRITICAL();
        Remote_Clear(&link->_dr16_can);
        link->_can_seq_inited = false;
        taskEXIT_CRITICAL();
    }

    link->dr16.ch0      = dr16_active.ch0;
    link->dr16.ch1      = dr16_active.ch1;
    link->dr16.ch2      = dr16_active.ch2;
    link->dr16.ch3      = dr16_active.ch3;
    link->dr16.ch4      = dr16_active.ch4;
    link->dr16.sw_left  = dr16_active.s1;
    link->dr16.sw_right = dr16_active.s2;

    /* DT7 滚轮向上拨一下开自瞄、再拨一下关自瞄 (带滞回防抖；离线自动清零) */
    if (!link->dr16.online)
    {
        link->dr16.auto_aim_flag   = false;
        link->_dr16_wheel_pressed  = false;
        link->dr16.zero_calibrated = false;
        link->dr16.ch0_zero        = 0;
        link->dr16.ch1_zero        = 0;
        link->dr16.ch2_zero        = 0;
        link->dr16.ch3_zero        = 0;
        link->_zero_sample_cnt     = 0U;
        link->_zero_sum[0]         = 0;
        link->_zero_sum[1]         = 0;
        link->_zero_sum[2]         = 0;
        link->_zero_sum[3]         = 0;
    }
    else
    {
        /* DR16 刚连上时自动采集约 100ms 均值作为中位零点偏置，消除摇杆零漂(如 ch1=-109) */
        if (!link->dr16.zero_calibrated)
        {
            link->_zero_sum[0] += dr16_active.ch0;
            link->_zero_sum[1] += dr16_active.ch1;
            link->_zero_sum[2] += dr16_active.ch2;
            link->_zero_sum[3] += dr16_active.ch3;
            link->_zero_sample_cnt++;
            if (link->_zero_sample_cnt >= RC_DR16_ZERO_SAMPLES)
            {
                int16_t avg0 = (int16_t)(link->_zero_sum[0] / (int32_t)RC_DR16_ZERO_SAMPLES);
                int16_t avg1 = (int16_t)(link->_zero_sum[1] / (int32_t)RC_DR16_ZERO_SAMPLES);
                int16_t avg2 = (int16_t)(link->_zero_sum[2] / (int32_t)RC_DR16_ZERO_SAMPLES);
                int16_t avg3 = (int16_t)(link->_zero_sum[3] / (int32_t)RC_DR16_ZERO_SAMPLES);
                link->dr16.ch0_zero        = (avg0 >= -RC_DR16_ZERO_MAX_ABS && avg0 <= RC_DR16_ZERO_MAX_ABS) ? avg0 : 0;
                link->dr16.ch1_zero        = (avg1 >= -RC_DR16_ZERO_MAX_ABS && avg1 <= RC_DR16_ZERO_MAX_ABS) ? avg1 : 0;
                link->dr16.ch2_zero        = (avg2 >= -RC_DR16_ZERO_MAX_ABS && avg2 <= RC_DR16_ZERO_MAX_ABS) ? avg2 : 0;
                link->dr16.ch3_zero        = (avg3 >= -RC_DR16_ZERO_MAX_ABS && avg3 <= RC_DR16_ZERO_MAX_ABS) ? avg3 : 0;
                link->dr16.zero_calibrated = true;
            }
        }

        if (!link->_dr16_wheel_pressed && dr16_active.ch4 >= RC_DR16_AUTOAIM_ON_TH)
        {
            link->_dr16_wheel_pressed = true;
            link->dr16.auto_aim_flag  = !link->dr16.auto_aim_flag;
        }
        else if (link->_dr16_wheel_pressed && dr16_active.ch4 <= RC_DR16_AUTOAIM_OFF_TH)
        {
            link->_dr16_wheel_pressed = false;
        }
    }

    /* 5. 判断 VTM03 并行链路在线状态 (在任务上下文做离线复位，安全无 ISR 竞争) */
    bool vtm_online = (link->vtm.rx_cnt > 0U) &&
                      ((now - link->vtm.last_rx_ms) <= RC_VTM_TIMEOUT_MS);

    if (link->_vtm_was_online && !vtm_online)
    {
        if (vt != NULL)
        {
            VTM_Reset(vt);
        }
        link->vtm.ch0            = 0;
        link->vtm.ch1            = 0;
        link->vtm.ch2            = 0;
        link->vtm.ch3            = 0;
        link->vtm.wheel          = 0;
        link->vtm.sw             = 1U;
        link->vtm.trigger        = false;
        link->vtm.left_key_flag  = false;
        link->vtm.right_key_flag = false;
        link->vtm.stop_flag      = false;
    }
    link->_vtm_was_online = vtm_online;

    link->vtm.online = vtm_online;
    if (!vtm_online)
    {
        link->vtm.rx_hz = 0U;
    }
    link->vtm.age_ms = (link->vtm.last_rx_ms > 0U) ? (now - link->vtm.last_rx_ms) : 0U;

    /* 6. 每 1000ms 更新双链路实时帧率 (Hz) */
    if ((now - link->_hz_tick_ms) >= 1000U)
    {
        link->_hz_tick_ms    = now;
        link->dr16.rx_hz     = link->dr16.online ? (uint16_t)link->_dr16_win_cnt : 0U;
        link->vtm.rx_hz      = link->vtm.online  ? (uint16_t)link->_vtm_win_cnt  : 0U;
        link->_dr16_win_cnt  = 0U;
        link->_vtm_win_cnt   = 0U;
    }

    /* 7. 顶层链路仲裁: DR16 优先，拔掉 DR16 自动无缝回退 VTM，均离线则安全归零 */
    RC_Source_e next_src = RC_SOURCE_NONE;
    if (link->dr16.online)
    {
        next_src = RC_SOURCE_DR16;
    }
    else if (link->vtm.online)
    {
        next_src = RC_SOURCE_VTM;
    }

    if (next_src != link->active_source)
    {
        link->active_source  = next_src;
        link->switch_cnt++;
        link->last_switch_ms = now;
    }

    link->dr16_origin = link->dr16.origin;
    link->dr16_online = link->dr16.online;
    link->vtm_online  = link->vtm.online;

    /* 8. 生成最终送入控制任务的统一指令 RC_Link.cmd */
    if (link->active_source == RC_SOURCE_DR16)
    {
        int16_t c0 = 0;
        int16_t c1 = 0;
        int16_t c2 = 0;
        int16_t c3 = 0;
        if (link->dr16.zero_calibrated)
        {
            c0 = apply_deadzone(subtract_zero_and_clamp(dr16_active.ch0, link->dr16.ch0_zero), RC_DR16_STICK_DEADZONE);
            c1 = apply_deadzone(subtract_zero_and_clamp(dr16_active.ch1, link->dr16.ch1_zero), RC_DR16_STICK_DEADZONE);
            c2 = apply_deadzone(subtract_zero_and_clamp(dr16_active.ch2, link->dr16.ch2_zero), RC_DR16_STICK_DEADZONE);
            c3 = apply_deadzone(subtract_zero_and_clamp(dr16_active.ch3, link->dr16.ch3_zero), RC_DR16_STICK_DEADZONE);
        }
        int16_t c4 = apply_deadzone(dr16_active.ch4, RC_DR16_STICK_DEADZONE);

        link->cmd.chassis_vx      = (float)c2;
        link->cmd.chassis_vy      = (float)(-c3);
        link->cmd.chassis_vw      = (float)c4;
        link->cmd.chassis_mode    = map_dr16_left_sw_to_chassis_mode(dr16_active.s1);
        link->cmd.chassis_kb_mode = false;
        link->cmd.chassis_kb_spin = false;
        link->cmd.yaw_input       = (int16_t)(-c0);
        link->cmd.pitch_input     = c1;
        link->cmd.auto_aim_on     = link->dr16.auto_aim_flag;

        /* 经典发射映射: 右拨杆 上=全关 / 中=开摩擦轮 / 下=开摩擦轮+拨弹 */
//        bool fric = (dr16_active.s2 == DR16_SW_MID) || (dr16_active.s2 == DR16_SW_DOWN);
//        bool trig = (dr16_active.s2 == DR16_SW_DOWN);
//        if (heat_limit_flag)
//        {
//            trig = false;
//        }
//        link->cmd.friction_on = fric;
//        link->cmd.trigger_on  = trig;
bool fric = (dr16_active.s2 == DR16_SW_MID) || (dr16_active.s2 == DR16_SW_DOWN);
bool trig = (dr16_active.s2 == DR16_SW_DOWN);
if (link->cmd.auto_aim_on)
{
    trig = trig && auto_shoot;
}
if (heat_limit_flag)
{
    trig = false;
}
link->cmd.friction_on = fric;
link->cmd.trigger_on  = trig;
    }
    else if (link->active_source == RC_SOURCE_VTM && vt != NULL)
    {
        link->cmd.chassis_vx      = (float)vt->data.rc_ch3;
        link->cmd.chassis_vy      = (float)(-vt->data.rc_ch2);
        link->cmd.chassis_vw      = (float)vt->data.rc_pause_button;
        link->cmd.chassis_mode    = vt->data.rc_s1;
        link->cmd.chassis_kb_mode = vt->data_flag.rc_stop_flag;
        link->cmd.chassis_kb_spin = vt->data.kb_ctrl;
        link->cmd.yaw_input       = (int16_t)(-vt->data.rc_ch0 - vt->data.mouse_x);
        link->cmd.pitch_input     = (int16_t)(vt->data.rc_ch1 + vt->data.mouse_y * 5);
        link->cmd.auto_aim_on     = (vt->data.mouse_mid || vt->data_flag.rc_left_key_flag);

        if (vt->data.mouse_mid)
        {
            bool trig = false;
            if (vt->data.mouse_right || auto_shoot)
            {
                if (vt->data.mouse_left)
                {
                    trig = true;
                }
            }
            if (heat_limit_flag)
            {
                trig = false;
            }
            link->cmd.friction_on = true;
            link->cmd.trigger_on  = trig;
        }
        else
        {
            bool trig = (vt->data.rc_trigger || vt->data.mouse_left);
            if (heat_limit_flag)
            {
                trig = false;
            }
            link->cmd.friction_on = (vt->data_flag.rc_right_key_flag || vt->data.mouse_right);
            link->cmd.trigger_on  = trig;
        }
    }
    else
    {
        link->cmd.chassis_vx      = 0.0f;
        link->cmd.chassis_vy      = 0.0f;
        link->cmd.chassis_vw      = 0.0f;
        link->cmd.chassis_mode    = 1U;
        link->cmd.chassis_kb_mode = false;
        link->cmd.chassis_kb_spin = false;
        link->cmd.yaw_input       = 0;
        link->cmd.pitch_input     = 0;
        link->cmd.friction_on     = false;
        link->cmd.trigger_on      = false;
        link->cmd.auto_aim_on     = false;
    }
}
