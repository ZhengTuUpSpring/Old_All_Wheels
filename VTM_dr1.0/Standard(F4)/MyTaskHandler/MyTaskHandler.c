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

Auto_Launch_t Auto;

extern Chassis_Power_Modul_t Chassis_Power_Modul;

void MyTaskInit(void)
{
    RC_Link_Init(&RC_Link);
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

float speed = 0;
void StartChassisTask(void *argument)
{
    Chassis_Power_Modul_Init(&Chassis_Power_Modul);
    for (;;)
    {
        //		xEventGroupWaitBits(ChassisInfoHandle,Chassis_Event_Bit,pdTRUE,pdTRUE,portMAX_DELAY);
        Auto_Launch_CheckTimeout(&Auto);
        RC_Link_Update(&RC_Link, &VTM);
        Chassis_Control(&Wheel[0],
                        RC_Link.cmd.chassis_vx,
                        RC_Link.cmd.chassis_vy,
                        RC_Link.cmd.chassis_vw,
                        RC_Link.cmd.chassis_kb_mode,
                        RC_Link.cmd.chassis_mode,
                        RC_Link.cmd.chassis_kb_spin,
                        -Gimbal.gm6020.angle);
        vTaskDelay(pdMS_TO_TICKS(2));
    }
}

void StartGimbalTask(void *argument)
{
    /* yaw 轴 6020 反馈频率 1kHz，超过该时间未收到反馈即认为电机还没上电/掉线 */
    const TickType_t xWaitTime = pdMS_TO_TICKS(5);
    uint32_t last_auto_rx_cnt = Auto.rx_cnt;
    bool     prev_auto_active = false;

    for (;;)
    {
        /* 阻塞等待 CAN 反馈通知：只有收到 yaw 电机反馈才进入串级 PID 控制，
           超时(电机离线)则跳过，不再向电机发送电流指令 */
        if (xTaskNotifyWait(0, 0, NULL, xWaitTime) == pdTRUE)
        {
            /* 实时二次校核 IMU 帧新鲜度，防止 Hipnuc 刚掉线时用旧角度跑闭环 */
            if (Hip.rx_cnt == 0U || (HAL_GetTick() - Hip.last_rx_ms) > HIPNUC_TIMEOUT_MS)
            {
                Hip.online = false;
            }

            bool auto_active = (RC_Link.cmd.auto_aim_on && Auto.online && (Auto.flag == 1));
            if (auto_active)
            {
                bool auto_new_frame = false;
                if (!prev_auto_active || (Auto.rx_cnt != last_auto_rx_cnt))
                {
                    auto_new_frame   = true;
                    last_auto_rx_cnt = Auto.rx_cnt;
                }
                Gimbal_Control(&Gimbal, Hip.hp.yaw, RC_Link.cmd.yaw_input, RC_Link.cmd.chassis_mode, -Auto.Yaw, true, auto_new_frame);
            }
            else
            {
                last_auto_rx_cnt = Auto.rx_cnt;
                Gimbal_Control(&Gimbal, Hip.hp.yaw, RC_Link.cmd.yaw_input, RC_Link.cmd.chassis_mode, 0.0f, false, false);
            }
            prev_auto_active = auto_active;
        }
        else
        {
            prev_auto_active = false;
            last_auto_rx_cnt = Auto.rx_cnt;
            Gimbal_Reset(&Gimbal, Hip.hp.yaw, Hip.online);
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
        xTaskNotifyWait(ulBitsToClearOnEntry, ulBitsToClearOnExit, 0, pdMS_TO_TICKS(50));

        bool got_valid = false;
        for (uint8_t k = 0; k < 8U; k++)
        {
            HIPNUC_STATE_t st = Hipnuc_Resolving(&Hip);
            if (st == HIPNUC_OK)
            {
                got_valid = true;
            }
            else if (st == HIPNUC_PACKEY_LESS || st == HIPNUC_PACKET_NOTFIND_FRAME_HEADER || st == HIPNUC_HANDLE_ERR)
            {
                break;
            }
        }

        Hipnuc_UpdateStatus(&Hip);

//        if (got_valid)
//        {
//            memcpy(&txbuf[0], &Hip.hp.yaw, sizeof(Hip.hp.yaw));
//            memcpy(&txbuf[4], &Hip.hp.pitch, sizeof(Hip.hp.pitch));
//            SendIMUInitInstruction(txbuf);
//        }
				
				if (got_valid)
{
    float tx_yaw   = Hip.hp.yaw;    /* Yaw 方向反了就改成 -Hip.hp.yaw */
    float tx_pitch = Hip.hp.pitch;  /* Pitch 方向反了就改成 -Hip.hp.pitch */

    /* 如果视觉要弧度(rad)而不是角度(°)，把下面两行取消注释：
    tx_yaw   *= 0.0174532925f;
    tx_pitch *= 0.0174532925f;
    */

    memcpy(&txbuf[0], &tx_yaw, sizeof(tx_yaw));
    memcpy(&txbuf[4], &tx_pitch, sizeof(tx_pitch));
    SendIMUInitInstruction(txbuf);
}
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
//			float exp_deg=
//				(Gimbal.epid.Exp>180.0f)?
//			  (Gimbal.epid.Exp -360.0f):
//			  Gimbal.epid .Exp;
//printf("%.2f,%.2f,%.2f,%.2f,%.1f\n",
//       exp_deg,    /* 通道0: 外环目标角度 (°) */
//       Gimbal.epid.Real,   /* 通道1: 外环实际角度 Hip.hp.yaw (°) */
//       Gimbal.ipid.Exp,    /* 通道2: 内环目标速度 (RPM) */
//       Gimbal.ipid.Real,   /* 通道3: 内环实际速度 gm6020.speed (RPM) */
//       Gimbal.ipid.Tout);  /* 通道4: 内环输出电流/电压 */
//			
//			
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
        vTaskDelay(pdMS_TO_TICKS(50));//测试10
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
            RC_Link_OnVTMFrame(&RC_Link, &VTM);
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
            RC_Link_OnVTMCanHeadFromISR(&RC_Link);
            xEventGroupSetBitsFromISR(VTMEventHandle, VTM_Head_Bit, &pxHigherPriorityTaskWoken);
        break;
		
        case VTM03TailId:
            memcpy(Vtm_Buffer + 8, Can2_Rx_Buf, 7);
            RC_Link_OnVTMCanTailFromISR(&RC_Link);
            xEventGroupSetBitsFromISR(VTMEventHandle, VTM_Tail_Bit, &pxHigherPriorityTaskWoken);
        break;
		
        case VTM03ResetId:
            VTM_Handle_Init(&VTM);
            RC_Link_OnVTMResetFromISR(&RC_Link);
        break;

        case DR16UpToDownId:
            RC_Link_OnDR16CanRxFromISR(&RC_Link, Can2_Rx_Buf);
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
        RC_Link_OnDR16UartRxFromISR(&RC_Link, Remote_Data, Size);
        /* 重新开启 DMA 空闲中断 */
        HAL_UARTEx_ReceiveToIdle_DMA(&huart3, Remote_Data, DR16_RX_BUF_LEN);
        __HAL_DMA_DISABLE_IT(&hdma_usart3_rx, DMA_IT_HT);
    }
    else if (huart->Instance == USART6)
    {
        judgSys_Event_CallBack(&Judg, Size);
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1)
    {
        Hipnuc_OnUartErrFromISR(&Hip);
    }
    else if (huart->Instance == USART3)
    {
        RC_Link_OnDR16UartErrFromISR(&RC_Link);
        Remote_Restart_DMA();
    }
}
