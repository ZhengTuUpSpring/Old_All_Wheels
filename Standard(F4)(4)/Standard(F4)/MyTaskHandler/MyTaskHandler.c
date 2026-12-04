 #include "MyTaskHandler.h"

extern osThreadId_t ChassisTaskHandle;
extern osThreadId_t UartRecvTaskHandle;
extern osEventFlagsId_t ChassisInfoHandle;
extern osThreadId_t GimbalTaskHandle;
extern osThreadId_t HipnucTaskHandle;
extern osThreadId_t JudgSysTaskHandle;
extern osEventFlagsId_t VTMEventHandle;

M3508_SinRing_t Wheel[4];
gm6020_handle_t Gimbal;

Hipnuc_Handle_t Hip;
uint8_t Hip_Buffer[HIPNNUC_BUFFER_SIZE] = {0};

judg_sys_handle_t Judg;
uint8_t Judg_Buffer[JUDGSYS_BUFFER_SIZE] = {0};

VTM_Handle_t VTM;
uint8_t Vtm_Buffer[VTM_Buffer_Size] = {0};

/* VTM 帧在线检测：只在成功解析一帧完整 VTM03 数据时刷新 */
volatile uint32_t VTM_LastTick = 0U;
volatile uint32_t VTM_FrameCount = 0U;

bool VTM_IsOnline(void)
{
    return (VTM_LastTick != 0U) &&
           ((HAL_GetTick() - VTM_LastTick) <= 200U);
}

/* 控制源仲裁：DR16 在线优先；否则用 VTM；都没有返回 0（停车） */
uint8_t Control_Source(void)
{
    if (Remote_IsOnline()) return 1U;
    if (VTM_IsOnline())    return 2U;
    return 0U;
}

Auto_Launch_t Auto;

/* 裁判系统剥离后，底盘/云台任务仍读 VTM 数据结构。
 * 这里把 DR16 解出的 RC 映射进去，上层逻辑不用改。
 * 右拨杆 s1 上 = 底盘停止；左拨杆 s2 选底盘模式：
 *   上 -> 1 底盘坐标系，中 -> 0 云台相对+自动回正，下 -> 2 小陀螺
 */
static void Remote_To_VTM(void)
{
    VTM.data.rc_ch0 = RC.ch0;
    VTM.data.rc_ch1 = RC.ch1;
    VTM.data.rc_ch2 = RC.ch2;   /* 左摇杆竖直 */
    VTM.data.rc_ch3 = RC.ch3;   /* 左摇杆水平 */
    VTM.data.rc_pause_button = RC.ch4; /* 滚轮 -> 底盘旋转 */

    VTM.data.rc_s1 = (RC.s2 == 1U) ? 1U : ((RC.s2 == 2U) ? 2U : 0U);
    VTM.data_flag.rc_stop_flag = false;

    VTM.data.mouse_mid = false;
    VTM.data.mouse_x = 0;
    VTM.data.mouse_y = 0;
    VTM.data_flag.rc_left_key_flag = false;
    VTM.data.kb_ctrl = false;
}

/* 把 DR16 的 RC 打包成头板 VTM03 帧（15 字节，head 8 + tail 7），经 CAN2 转发给头板。
 * 帧格式与头板 SendVTMHead/TailInstruction 一致：
 *   [0..5] 四通道 + s1/rc_stop/rc_left_key, [6..7] rc_right_key/pause/trigger,
 *   [8..9] mouse_x, [10..11] mouse_y, [12] 鼠标键, [13..14] 键盘字节。
 * DT7 映射：右摇杆 X→yaw, Y→pitch；左摇杆→底盘；滚轮→底盘旋转；
 *          右拨杆 s1：上=急停, 中=待机, 下=允许连发。 */
static void RC_To_Head_VTM(void)
{
    uint8_t p[15] = {0};
    uint16_t v0 = (uint16_t)(RC.ch0 + 1024);
    uint16_t v1 = (uint16_t)(RC.ch1 + 1024);
    uint16_t v2 = (uint16_t)(RC.ch2 + 1024);
    uint16_t v3 = (uint16_t)(RC.ch3 + 1024);
    uint16_t vp = (uint16_t)(RC.ch4 + 1024);

    v0 &= 0x07ff; v1 &= 0x07ff; v2 &= 0x07ff; v3 &= 0x07ff; vp &= 0x07ff;

    p[0] = (uint8_t)(v0 & 0xff);
    p[1] = (uint8_t)(((v0 >> 8) & 0x07) | ((v1 & 0x1f) << 3));
    p[2] = (uint8_t)(((v1 >> 5) & 0x3f) | ((v2 & 0x03) << 6));
    p[3] = (uint8_t)((v2 >> 2) & 0xff);
    p[4] = (uint8_t)(((v2 >> 10) & 0x01) | ((v3 & 0x7f) << 1));
    p[5] = (uint8_t)(((v3 >> 7) & 0x0f) | ((RC.s1 & 0x03) << 4));

    if (RC.s1 == 1U) p[5] |= 0x40;                 /* rc_stop：右拨杆上=急停 */

    p[6]  = (uint8_t)((vp & 0x7f) << 1);           /* 滚轮 -> pause_button */
    p[7]  = (uint8_t)((vp >> 7) & 0x0f);
    {
        uint8_t fire = (RC.s1 == 2U) ? 1U : 0U;    /* 右拨杆下=连发允许 */
        p[12] = (uint8_t)((fire << 4) | (fire << 2) | fire); /* mouse_mid/right/left */
    }

    SendDR162HeadInstruction(p);
    SendDR162TailInstruction(p + 8);
}

extern Chassis_Power_Modul_t Chassis_Power_Modul;

void MyTaskInit(void)
{
    Remote_Init(&RC);
    VTM_Handle_Init(&VTM);
    Chassis_Init(&Wheel[0]);
    Gimbal_Init(&Gimbal);
    Auto_Launch_Init(&Auto);
    CAN_Init();
}
void fire_task(void)
{
    uint8_t txbuf[8] = {0};

    txbuf[0] = (int16_t)Judg.sys.heat.shooter_17mm_1_barrel_heat >> 8 & 0xFF;
    txbuf[1] = (int16_t)Judg.sys.heat.shooter_17mm_1_barrel_heat & 0xFF;

    txbuf[2] = (int16_t)Judg.sys.robot_status.shooter_barrel_heat_limit >> 8 & 0xFF;
    txbuf[3] = (int16_t)Judg.sys.robot_status.shooter_barrel_heat_limit & 0xFF;

    txbuf[4] = (int16_t)Judg.sys.buff.cooling_buff >> 8 & 0xFF;
    txbuf[5] = (int16_t)Judg.sys.buff.cooling_buff & 0xFF;

    fireInitInstruction(txbuf);
}

/* ================= 底盘缓启动（软启动） =================
 * 作用在底盘的三个摇杆输入轴 x/y/w 上，限制目标值的加速度，降低 3508 峰值电流。
 * 实测条件：摇杆 0→满 对应轮速 0~3000rpm，T=0.4s 时峰值电流 8.2A→2.0A。
 * T=0 关闭缓启动（直接输出目标值）。
 */
#define CHASSIS_SOFTSTART_T     0.4f     /* 软启动时间：满量程走完所需秒数，0=关闭 */
#define CHASSIS_SOFTSTART_LIMIT 660.0f   /* 单轴满量程（摇杆量纲，VTM/DR16 均为 ±660） */

/* DWT 周期计数器：周期级分辨率实测 dt，比 HAL_GetTick 的 1ms 更准 */
static uint32_t SS_CycleCnt(void)
{
    static uint8_t init = 0;
    if (!init)
    {
        CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
        DWT->CYCCNT = 0;
        DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
        init = 1;
    }
    return DWT->CYCCNT;
}

/* cur: 上一拍实际输出(状态)  des: 本拍目标  limit: 满量程  dt: 真实间隔  T: 软启动时间 */
static float soft_start_axis(float cur, float des, float limit, float dt, float T)
{
    if (T <= 0.0f) return des;                       /* T=0 关闭缓启动 */
    const float max_step = fabsf(limit) * dt / T;    /* 每拍最大步长 */
    if (max_step <= 1e-9f) return des;               /* 防除零 */
    return cur + max_step * tanhf((des - cur) / max_step);
}

float speed = 0;
void StartChassisTask(void *argument)
{
    Chassis_Power_Modul_Init(&Chassis_Power_Modul);

    /* 缓启动状态：保存上一拍三个轴的实际输出，必须每拍回写，否则缓启动失效 */
    static float ss_out_x = 0.0f, ss_out_y = 0.0f, ss_out_w = 0.0f;
    static uint32_t ss_cyc_last = 0;

    for (;;)
    {
        /* 真实 dt：用 DWT 周期计数，首拍或间隔异常时退回 2ms 标称值 */
        uint32_t cyc_now = SS_CycleCnt();
        float dt = (ss_cyc_last != 0) ? (float)(cyc_now - ss_cyc_last) / (float)SystemCoreClock : 0.002f;
        ss_cyc_last = cyc_now;
        if (dt <= 0.0f || dt > 0.1f) dt = 0.002f;   /* 首拍/打断/溢出保护 */

        /* 双模仲裁：DR16 在线优先，其次 VTM，都没有则停车 */
        uint8_t src = Control_Source();

        /* DR16 模式下只用手柄摇杆，屏蔽 VTM 的键盘残留量(mag)，避免两路叠加漂移 */
        float mag_x = (src == 2U) ? VTM.mag.xmag : 0.0f;
        float mag_y = (src == 2U) ? VTM.mag.ymag : 0.0f;
        float des_x = VTM.data.rc_ch3 + mag_x;
        float des_y = -(VTM.data.rc_ch2 + mag_y);
        float des_w = VTM.data.rc_pause_button;

        /* 源 1=DR16：右拨杆 s1 在上 → 停（安全位）
         * 源 2=VTM ：裁判/头板的急停标志 rc_stop_flag → 停
         * 源 0=两路都离线 → 强制停，防止失控 */
        bool estop = (src == 0U) ||
                     (src == 1U && RC.s1 == 1U) ||
                     (src == 2U && VTM.data_flag.rc_stop_flag);

        float x, y, w;
        if (estop)
        {
            /* 急停：立即停车并清零缓启动状态，安全优先，不走缓启动 */
            x = y = w = 0.0f;
            ss_out_x = ss_out_y = ss_out_w = 0.0f;
        }
        else
        {
            /* 正常：三轴各自缓启动，返回值回写状态 */
            x = ss_out_x = soft_start_axis(ss_out_x, des_x, CHASSIS_SOFTSTART_LIMIT, dt, CHASSIS_SOFTSTART_T);
            y = ss_out_y = soft_start_axis(ss_out_y, des_y, CHASSIS_SOFTSTART_LIMIT, dt, CHASSIS_SOFTSTART_T);
            w = ss_out_w = soft_start_axis(ss_out_w, des_w, CHASSIS_SOFTSTART_LIMIT, dt, CHASSIS_SOFTSTART_T);
        }

        //		xEventGroupWaitBits(ChassisInfoHandle,Chassis_Event_Bit,pdTRUE,pdTRUE,portMAX_DELAY);
        Chassis_Control(&Wheel[0],
                        x,
                        y,
                        w,
                        VTM.data_flag.rc_stop_flag,
                        VTM.data.rc_s1,
                        VTM.data.kb_ctrl,
                        -Gimbal.gm6020.angle);
        vTaskDelay(pdMS_TO_TICKS(2));
    }
}

void StartGimbalTask(void *argument)
{
    /* yaw 轴 6020 反馈频率 1kHz，超过该时间未收到反馈即认为电机还没上电/掉线 */
    const TickType_t xWaitTime = pdMS_TO_TICKS(5);

    for (;;)
    {
        /* 阻塞等待 CAN 反馈通知：只有收到 yaw 电机反馈才进入串级 PID 控制，
           超时(电机离线)则跳过，不再向电机发送电流指令 */
        if (xTaskNotifyWait(0, 0, NULL, xWaitTime) == pdTRUE)
        {
            /* DR16 与 VTM 任一在线即可控制云台；两路都离线归零 */
            int16_t yaw_speed = (Control_Source() != 0U) ?
                                (int16_t)(-VTM.data.rc_ch0 - VTM.data.mouse_x) : 0;
            if (VTM.data.mouse_mid || VTM.data_flag.rc_left_key_flag)
            {
                Gimbal_Control(&Gimbal, Hip.hp.yaw, yaw_speed, VTM.data.rc_s1, -Auto.Yaw, Auto.flag);
            }
            else
            {
                Gimbal_Control(&Gimbal, Hip.hp.yaw, yaw_speed, VTM.data.rc_s1, 0, 0);
            }
        }
		vTaskDelay(pdMS_TO_TICKS(2));
    }
}

void StartHipnucTask(void *argument)
{
    Hipnuc_Init(&Hip, &huart1, HipnucTaskHandle, Hip_Buffer, HIPNNUC_BUFFER_SIZE);
    const uint32_t ulBitsToClearOnEntry = 0x00000000;
    const uint32_t ulBitsToClearOnExit = 0xFFFFFFFF;
    for (;;)
    {
        uint8_t txbuf[8];
        xTaskNotifyWait(ulBitsToClearOnEntry, ulBitsToClearOnExit, 0, portMAX_DELAY);
        Hipnuc_Resolving(&Hip);

        memcpy(&txbuf[0], &Hip.hp.yaw, sizeof(Hip.hp.yaw));
        memcpy(&txbuf[4], &Hip.hp.pitch, sizeof(Hip.hp.pitch));
        SendIMUInitInstruction(txbuf);
    }
}

void StartJudgSysTask(void *argument)
{
    judg_sys_handle_t_init(&Judg, &huart6, JudgSysTaskHandle, Judg_Buffer, JUDGSYS_BUFFER_SIZE);
    const uint32_t ulBitsToClearOnEntry = 0x00000000;
    const uint32_t ulBitsToClearOnExit = 0xFFFFFFFF;
    for (;;)
    {
        xTaskNotifyWait(ulBitsToClearOnEntry, ulBitsToClearOnExit, 0, portMAX_DELAY);
        judging_system_data_process(&Judg);
    }
}

void StartUartRecvTask(void *argument)
{
    for (;;)
    {
        //		if(RC.s1 == 1)
        //		{
        //			speed = 0.0f;
        //		}else if(RC.s1 == 3)
        //		{
        //			speed = 100.0f;
        //		}
        //		printf("%f,%f,%f\n",Chassis_Power_Modul.act_chassis_power,Wheel[0].m3508.Current*Wheel_T_Coeff,Wheel[0].m3508.Velocity * Velocity_Constant);
//        printf("%f,%f\n",Chassis_Power_Modul.act_chassis_power,Chassis_Power_Modul.wheel.pre_chassis_power);
//		printf("%d\n",Wheel[0].m3508.Velocity);
        fire_task();
        vTaskDelay(pdMS_TO_TICKS(50));
        //		HAL_UART_Receive(&huart1,(uint8_t *)uart_recv_buf,sizeof(uart_recv_buf),1);
        //		vTaskDelay(pdMS_TO_TICKS(1));
    }
}

void StartVTMTask(void *argument)
{
    for (;;)
    {
        xEventGroupWaitBits(VTMEventHandle, VTMEvent_Bit, pdTRUE, pdTRUE, portMAX_DELAY);
        if (VTM_Recv_Process(&VTM, Vtm_Buffer))
        {
            /* 收到一帧完整 VTM03 数据：刷新在线时间戳并累加帧计数
               调试器 Watch VTM_FrameCount，持续增长就说明 CAN2 上 VTM 帧在发 */
            VTM_LastTick = HAL_GetTick();
            VTM_FrameCount++;
        }
    }
}

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    if (hcan->Instance == CAN1)
    {
        CAN_RxHeaderTypeDef CAN_RxStructure;
        uint8_t Can1_Rx_Buf[8];
        HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &CAN_RxStructure, Can1_Rx_Buf);
        BaseType_t pxHigherPriorityTaskWoken = pdFALSE;
        switch (CAN_RxStructure.StdId)
        {
        case LeftFrontId:
            M3508_Data_Resolving(&Wheel[0].m3508, Can1_Rx_Buf);
            xEventGroupSetBitsFromISR(ChassisInfoHandle, ChassisLeftFront_Event_Bit, &pxHigherPriorityTaskWoken);
        break;
		
        case RightFrontId:
            M3508_Data_Resolving(&Wheel[1].m3508, Can1_Rx_Buf);
            xEventGroupSetBitsFromISR(ChassisInfoHandle, ChassisRightFront_Event_Bit, &pxHigherPriorityTaskWoken);
        break;
		
        case RightRearId:
            M3508_Data_Resolving(&Wheel[2].m3508, Can1_Rx_Buf);
            xEventGroupSetBitsFromISR(ChassisInfoHandle, ChassisRightRear_Event_Bit, &pxHigherPriorityTaskWoken);
        break;
		
        case LeftRearId:
            M3508_Data_Resolving(&Wheel[3].m3508, Can1_Rx_Buf);
            xEventGroupSetBitsFromISR(ChassisInfoHandle, ChassisLeftRear_Event_Bit, &pxHigherPriorityTaskWoken);
        break;
		
        case GimbalRxId:
            GM6020_Data_Resolving(&Gimbal, Can1_Rx_Buf);
            xTaskNotifyFromISR(GimbalTaskHandle, 0, eNoAction, &pxHigherPriorityTaskWoken);
		break;
		
        default:
            break;
        }
        if (pxHigherPriorityTaskWoken != pdFALSE)
        {
            portYIELD_FROM_ISR(pxHigherPriorityTaskWoken);
        }
    }
    else if (hcan->Instance == CAN2)
    {
        CAN_RxHeaderTypeDef CAN_RxStructure;
        uint8_t Can2_Rx_Buf[8];
        HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &CAN_RxStructure, Can2_Rx_Buf);
        BaseType_t pxHigherPriorityTaskWoken = pdFALSE;
        switch (CAN_RxStructure.StdId)
        {
        case SuperCapId: //0x2FF
            Recv_SuperCap_Data(&Chassis_Power_Modul, Can2_Rx_Buf);
        break;
		
        case AutoLaunchId:
            Recv_Auto_Message(&Auto, Can2_Rx_Buf);
        break;
		
        case VTM03HeadId:
            memcpy(Vtm_Buffer, Can2_Rx_Buf, 8);
            xEventGroupSetBitsFromISR(VTMEventHandle, VTM_Head_Bit, &pxHigherPriorityTaskWoken);
        break;
		
        case VTM03TailId:
            memcpy(Vtm_Buffer + 8, Can2_Rx_Buf, 7);
            xEventGroupSetBitsFromISR(VTMEventHandle, VTM_Tail_Bit, &pxHigherPriorityTaskWoken);
        break;
		
        case VTM03ResetId:
            VTM_Handle_Init(&VTM);
        break;
		
        default:
            break;
        }
        if (pxHigherPriorityTaskWoken != pdFALSE)
        {
            portYIELD_FROM_ISR(pxHigherPriorityTaskWoken);
        }
    }
}

/*遥控器数据中断回调函数*/
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    if (huart->Instance == USART1)
    {
        Hipnuc_Event_Callback(&Hip, Size);
    }
    else if (huart->Instance == USART3)
    {
        Remote_Data_Resolving(&RC, Remote_Data);
        Remote_To_VTM();
        RC_To_Head_VTM();   /* DR16 数据经 CAN2 转发给头板，控发射与 pitch */
        Remote_LastTick = HAL_GetTick();
        /*重新开启DMA空闲中断*/
        HAL_UARTEx_ReceiveToIdle_DMA(&huart3, Remote_Data, 36);
        __HAL_DMA_DISABLE_IT(&hdma_usart3_rx, DMA_IT_HT);
    }
    else if (huart->Instance == USART6)
    {
        judgSys_Event_CallBack(&Judg, Size);
    }
}
