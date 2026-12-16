#ifndef RC_LINK_H
#define RC_LINK_H

#include "stdint.h"
#include "stdbool.h"
#include "Remote.h"
#include "VTM03.h"

/* 链路离线超时阈值 (ms) */
#define RC_DR16_TIMEOUT_MS      250U
#define RC_VTM_TIMEOUT_MS       500U
#define RC_DR16_STICK_DEADZONE  5

/* DR16 上电/重连自动采集摇杆中位零点偏置 (解决摇杆中位漂移如 ch1=-109 导致自动低头) */
#define RC_DR16_ZERO_SAMPLES    50U    /* 约 100ms (2ms 周期 × 50 次) 自动采集均值 */
#define RC_DR16_ZERO_MAX_ABS    200    /* 仅当均值在 ±200 内才采纳，防止开机推杆误校零 */

/* DT7 左上滚轮向上拨动自瞄翻转阈值 (带滞回防抖: >=300触发, <=120复位) */
#define RC_DR16_AUTOAIM_ON_TH   300
#define RC_DR16_AUTOAIM_OFF_TH  120

/* 当前实际生效的控制源 (Keil/EIDE Watch 顶层状态) */
typedef enum
{
    RC_SOURCE_NONE = 0, /* 双链路均离线 -> 安全归零 */
    RC_SOURCE_DR16 = 1, /* DT7/DR16 链路控车 (高优先级) */
    RC_SOURCE_VTM  = 2  /* 图传 VTM03 链路控车 */
} RC_Source_e;

/* DR16 数据在本板的来源路径 */
typedef enum
{
    DR16_ORIGIN_NONE        = 0, /* 未检测到 DR16 */
    DR16_ORIGIN_LOCAL_UART3 = 1, /* DR16 直接插在本板 USART3 (本板解析并经 CAN2 转发给对端) */
    DR16_ORIGIN_CAN2_RELAY  = 2  /* DR16 插在对端板，经 CAN2 透传至本板 */
} RC_DR16_Origin_e;

/* DR16 链路调试观测信息 */
typedef struct
{
    bool             online;           /* DR16 当前在线标志 */
    RC_DR16_Origin_e origin;           /* 数据来源: 本地串口3 / CAN2透传 */
    uint16_t         rx_hz;            /* 实时有效帧率 (Hz, 正常约 70Hz) */
    uint32_t         uart_rx_cnt;      /* 本板 USART3 有效帧计数 */
    uint32_t         uart_err_cnt;     /* 本板 USART3 长度/范围/硬件错误计数 */
    uint32_t         uart_recover_cnt; /* 本板 USART3 热插拔自动重启次数 */
    uint32_t         can_tx_cnt;       /* 本板 CAN2 转发 DR16 成功次数 */
    uint32_t         can_tx_err_cnt;   /* 本板 CAN2 转发 DR16 失败次数 */
    uint32_t         can_rx_cnt;       /* 本板 CAN2 收到对端 DR16 帧次数 */
    uint32_t         can_lost_cnt;     /* CAN2 透传丢帧计数 (seq 跳变检测) */
    uint8_t          can_last_seq;     /* 最近一次 CAN2 透传序号 (0~15) */
    uint32_t         last_rx_ms;       /* 最近一次有效帧时刻 (ms) */
    uint32_t         age_ms;           /* 距上次收帧耗时 (ms) */

    /* 解析后的 DT7 实时通道值 */
    int16_t          ch0;              /* 右摇杆左右 (-660~660) */
    int16_t          ch1;              /* 右摇杆上下 (-660~660) */
    int16_t          ch2;              /* 左摇杆左右 (-660~660) */
    int16_t          ch3;              /* 左摇杆上下 (-660~660) */
    int16_t          ch4;              /* 左上滚轮   (-660~660) */
    uint8_t          sw_left;          /* 左拨杆 (1:上/跟随, 3:中/分离, 2:下/小陀螺) */
    uint8_t          sw_right;         /* 右拨杆 (1:上/关, 3:中/摩擦轮, 2:下/发射)   */
    bool             auto_aim_flag;    /* 滚轮向上拨一下翻转的自瞄使能标志 */
    bool             zero_calibrated;  /* 摇杆中位零点自动校准完成标志 */
    int16_t          ch0_zero;         /* ch0 自动标定中位偏置 */
    int16_t          ch1_zero;         /* ch1 自动标定中位偏置 */
    int16_t          ch2_zero;         /* ch2 自动标定中位偏置 */
    int16_t          ch3_zero;         /* ch3 自动标定中位偏置 */
} RC_DR16_Debug_t;

/* VTM03 图传链路调试观测信息 */
typedef struct
{
    bool     online;          /* VTM03 当前在线标志 */
    uint16_t rx_hz;           /* 实时有效帧率 (Hz) */
    uint32_t rx_cnt;          /* 有效拼包帧计数 (下板: CAN2 Head+Tail 拼包成功) */
    uint32_t err_cnt;         /* 异常/复位计数 (收到 VTM03ResetId 或解包失败) */
    uint32_t can_head_cnt;    /* CAN2 收到 0x400 Head 帧计数 */
    uint32_t can_tail_cnt;    /* CAN2 收到 0x401 Tail 帧计数 */
    uint32_t can_reset_cnt;   /* CAN2 收到 0x402 Reset 帧计数 */
    uint32_t last_rx_ms;      /* 最近一次有效帧时刻 (ms) */
    uint32_t age_ms;          /* 距上次收帧耗时 (ms) */

    /* VTM03 实时通道快照 */
    int16_t  ch0;
    int16_t  ch1;
    int16_t  ch2;
    int16_t  ch3;
    int16_t  wheel;
    uint8_t  sw;
    bool     trigger;
    bool     left_key_flag;
    bool     right_key_flag;
    bool     stop_flag;
} RC_VTM_Debug_t;

/* 经双链路仲裁后最终输出到执行机构的统一控制指令 */
typedef struct
{
    float   chassis_vx;       /* 底盘 X 平移 */
    float   chassis_vy;       /* 底盘 Y 平移 */
    float   chassis_vw;       /* 底盘 W 旋转 */
    uint8_t chassis_mode;     /* 0:跟随, 1:分离, 2:小陀螺 */
    bool    chassis_kb_mode;  /* false:遥控模式, true:键鼠模式 */
    bool    chassis_kb_spin;  /* 键鼠小陀螺 */
    int16_t yaw_input;        /* Yaw 输入 */
    int16_t pitch_input;      /* Pitch 输入 */
    bool    friction_on;      /* 摩擦轮使能预览 */
    bool    trigger_on;       /* 拨弹使能预览 */
    bool    auto_aim_on;      /* 自瞄使能 */
} RC_Control_Cmd_t;

/* 顶层双链路管理与 Debug 观测总结构体 (在 Keil/EIDE Watch 中直接添加 RC_Link) */
typedef struct
{
    /* 一级总览状态 */
    RC_Source_e      active_source;   /* 当前生效控车链路: NONE / DR16 / VTM */
    RC_DR16_Origin_e dr16_origin;     /* DR16 来源: NONE / LOCAL_UART3 / CAN2_RELAY */
    bool             dr16_online;     /* DR16 在线状态 */
    bool             vtm_online;      /* VTM  在线状态 */
    uint32_t         switch_cnt;      /* 控车链路切换次数 */
    uint32_t         last_switch_ms;  /* 上次切换时刻 (ms) */

    /* 双链路并行观测 */
    RC_DR16_Debug_t  dr16;
    RC_VTM_Debug_t   vtm;

    /* 最终生效指令 */
    RC_Control_Cmd_t cmd;

    /* 内部运行状态 (无需在 Debug 中关注) */
    Remote_Channel    _dr16_local;
    Remote_Channel    _dr16_can;
    volatile uint32_t _local_last_ms;
    volatile uint32_t _can_last_ms;
    volatile uint8_t  _local_tx_pending;
    volatile uint8_t  _can_force_offline;
    volatile uint8_t  _vtm_force_offline;
    bool              _local_was_online;
    bool              _vtm_was_online;
    bool              _can_seq_inited;
    bool              _dr16_wheel_pressed;
    uint8_t           _tx_seq;
    uint32_t          _hz_tick_ms;
    uint32_t          _uart_check_ms;
    volatile uint32_t _dr16_win_cnt;
    volatile uint32_t _vtm_win_cnt;
    uint16_t          _zero_sample_cnt;
    int32_t           _zero_sum[4];
} RC_Link_Handle_t;

extern RC_Link_Handle_t RC_Link;

void RC_Link_Init(RC_Link_Handle_t *link);

/* 中断回调入口 */
void RC_Link_OnDR16UartRxFromISR(RC_Link_Handle_t *link, const uint8_t *buf, uint16_t size);
void RC_Link_OnDR16UartErrFromISR(RC_Link_Handle_t *link);
void RC_Link_OnDR16CanRxFromISR(RC_Link_Handle_t *link, const uint8_t buf[8]);
void RC_Link_OnVTMCanHeadFromISR(RC_Link_Handle_t *link);
void RC_Link_OnVTMCanTailFromISR(RC_Link_Handle_t *link);
void RC_Link_OnVTMResetFromISR(RC_Link_Handle_t *link);

/* 任务上下文入口 */
void RC_Link_OnVTMFrame(RC_Link_Handle_t *link, const VTM_Handle_t *vt);
void RC_Link_Update(RC_Link_Handle_t *link, VTM_Handle_t *vt);

#endif
