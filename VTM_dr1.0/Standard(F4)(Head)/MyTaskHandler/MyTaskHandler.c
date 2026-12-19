#include "MyTaskHandler.h"

extern osThreadId_t LaunchTaskHandle;
extern osThreadId_t PitchTaskHandle;
extern osThreadId_t VTMTaskHandle;
extern osThreadId_t UartRecvTaskHandle;

extern M2006_Handle_t Driver;
extern M3508_SinRing_t Trigger[2];
extern DM_4310_Handle_t DM_4310; /* 达妙 4310 MIT Pitch 电机 */

VTM_Handle_t VTM;
uint8_t Vtm_Buffer[VTM_BUFFER_SIZE] = {0};

/* ---- CAN1 / 达妙 4310 反馈诊断计数器（Keil Watch 直接查看）---- */
volatile uint32_t gCan1RxCnt = 0;
volatile uint16_t gCan1LastId = 0;
volatile uint32_t gDmParseCnt = 0;
volatile uint16_t gDmLastRxId = 0;
volatile uint16_t gCan1IdLog[8] = {0};
volatile uint8_t  gCan1IdLogCnt = 0;

Auto_Launch_t Auto;
Fire_Limit_t fire;

void MyTaskInit(void)
{
	RC_Link_Init(&RC_Link);
	Remote_Init(&RC);
	Trigger_Init(&Trigger[0]);
	DM_4310_Init(&DM_4310); /* Pitch 改用达妙 4310 MIT 模式 */
	M2006_Handle_Init(&Driver);
	CAN_Init();
}

void StartLaunchTask(void *argument)
{
	Auto_Launch_Init(&Auto);
	Fire_limit_Init(&fire);
	for (;;)
	{
		FireLimit_Control(&fire, 0);
		Auto_Launch_CheckTimeout(&Auto);
		RC_Link_Update(&RC_Link, &VTM, Auto.shoot, fire.q_flag);
		Launch_Control(&Trigger[0], &Driver, RC_Link.cmd.friction_on, RC_Link.cmd.trigger_on);
		vTaskDelay(pdMS_TO_TICKS(2));
	}
}

void StartPitchTask(void *argument)
{
	/* 达妙 4310 上电需 200~500ms 才响应 CAN，先等待电机完成启动 */
	vTaskDelay(pdMS_TO_TICKS(400));

	/* 切换/确认 MIT 模式，读取 PMAX/VMAX/TMAX 并发送一次使能 */
	DM_4310_Modify(&DM_4310);

	/* 清除可能残留的通知，避免误判使能成功 */
	xTaskNotifyWait(0x00000000, 0xFFFFFFFF, NULL, 0);

	/* 清错 + 重试使能，直到收到反馈且状态为 Enable */
	for (uint8_t i = 0; i < 10; i++)
	{
		DM_Motor_Clear_Error(&DM_4310.dm);
		vTaskDelay(pdMS_TO_TICKS(5));
		DM_Motor_Enable(&DM_4310.dm);
		vTaskDelay(pdMS_TO_TICKS(100));

		if ((xTaskNotifyWait(0x00000000, 0xFFFFFFFF, NULL, pdMS_TO_TICKS(50)) == pdTRUE) &&
		    (DM_4310.dm.status == Enable))
		{
			break;
		}
	}

	uint32_t last_reenable_ms = HAL_GetTick();
	uint32_t last_auto_rx_cnt = Auto.rx_cnt;
	bool     prev_auto_active = false;
	for (;;)
	{
		/* 若电机晚于主控上电或运行中掉使能，每 200ms 自动清错并重使能 */
		if (DM_4310.dm.status != Enable)
		{
			prev_auto_active = false;
			last_auto_rx_cnt = Auto.rx_cnt;
			uint32_t now = HAL_GetTick();
			if ((now - last_reenable_ms) >= 200U)
			{
				last_reenable_ms = now;
				DM_Motor_Clear_Error(&DM_4310.dm);
				vTaskDelay(pdMS_TO_TICKS(2));
				DM_Motor_Enable(&DM_4310.dm);
			}
		}
		else
		{
			bool auto_active = (RC_Link.cmd.auto_aim_on && Auto.online && (Auto.flag == 1));
			if (auto_active)
			{
				bool auto_new_frame = false;
				if (!prev_auto_active || (Auto.rx_cnt != last_auto_rx_cnt))
				{
					auto_new_frame   = true;
					last_auto_rx_cnt = Auto.rx_cnt;
				}
				/* 视觉 0x520 约定抬头为正、低头为负；4310 电机角度减小为抬头、增大为低头，故必须取负号 -Auto.Pitch */
				DM_4310_Pitch_Control(&DM_4310, RC_Link.cmd.pitch_input, -Auto.Pitch, true, auto_new_frame);
			}
			else
			{
				last_auto_rx_cnt = Auto.rx_cnt;
				DM_4310_Pitch_Control(&DM_4310, RC_Link.cmd.pitch_input, 0.0f, false, false);
			}
			prev_auto_active = auto_active;
		}
		vTaskDelay(pdMS_TO_TICKS(2));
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
		//		printf("%f,%f\n",Chassis_Power_Modul.act_chassis_power,Chassis_Power_Modul.wheel.pre_chassis_power);
//		float vel = 0.0f;
//		if (VTM.data.rc_left_key == true)
//		{
//			vel = 188.0f;
//		}
//		else if (VTM.data.rc_right_key == true)
//		{
//			vel = 200.0f;
//		}
//		else
//		{
//			vel = 188.0f;
//		}
		//		printf("%f,%f\n",pitch.gm6020.angle,vel);
		//		printf("%d\n",-Driver.m2006.speed);
		vTaskDelay(pdMS_TO_TICKS(50));
		//		HAL_UART_Receive(&huart1,(uint8_t *)uart_recv_buf,sizeof(uart_recv_buf),1);
		//		vTaskDelay(pdMS_TO_TICKS(1));
	}
}

void StartVTMTask(void *argument)
{
	const uint32_t ulBitsToClearOnEntry = 0x00000000;
	const uint32_t ulBitsToClearOnExit = 0xFFFFFFFF;
	VTM_Handle_Init(&VTM, &huart6, VTMTaskHandle, Vtm_Buffer, VTM_BUFFER_SIZE);
	for (;;)
	{
		xTaskNotifyWait(ulBitsToClearOnEntry, ulBitsToClearOnExit, 0, portMAX_DELAY);
		VTM_STATUS_t st;
		while ((st = VTM_Recv_Process(&VTM)) == VTM_OK)
		{
			RC_Link_OnVTMFrame(&RC_Link, &VTM, VTM.last_can_tx_ok);
		}
		if (st == VTM_CRC_ERROR || st == VTM_PACKET_ERROR)
		{
			RC_Link_OnVTMError(&RC_Link);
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
		gCan1RxCnt++;
		gCan1LastId = CAN_RxStructure.StdId;
		{
			uint8_t _seen = 0;
			for (uint8_t _k = 0; _k < gCan1IdLogCnt; _k++)
			{
				if (gCan1IdLog[_k] == CAN_RxStructure.StdId) { _seen = 1; break; }
			}
			if (!_seen && gCan1IdLogCnt < 8)
			{
				gCan1IdLog[gCan1IdLogCnt++] = CAN_RxStructure.StdId;
			}
		}
		BaseType_t pxHigherPriorityTaskWoken = pdFALSE;
		switch (CAN_RxStructure.StdId)
		{
			case Trigger1Id:
				M3508_Data_Resolving(&Trigger[0].m3508, Can1_Rx_Buf);
				break;
			case Trigger2Id:
				M3508_Data_Resolving(&Trigger[1].m3508, Can1_Rx_Buf);
				break;
			case DriverId:
				M2006_Data_Resolving(&Driver.m2006, Can1_Rx_Buf);
				break;
			case DM_MotorFBId + DM_MotorId:        /* 0x105: MST_ID = 0x105 */
			case DM_MotorFBId_Def + DM_MotorId:    /* 0x15 : 出厂默认 MST_ID = 0x10+id */
			case DM_MotorFBId_Mst:                 /* 0x05 : Master ID = 0x05 */
			case DM_MotorFBId:                     /* 0x100: MST_ID = 0x100 */
				gDmParseCnt++;
				gDmLastRxId = CAN_RxStructure.StdId;
				DM_Motor_Reso_Data(&DM_4310.dm, Can1_Rx_Buf);
				xTaskNotifyFromISR(PitchTaskHandle, 0, eNoAction, &pxHigherPriorityTaskWoken);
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
			case AutoLaunchRxId:
				Recv_Auto_Message(&Auto, Can2_Rx_Buf);
				break;
			case FireLimitId:
				Recv_FireLimit_Message(&fire, Can2_Rx_Buf);
				break;
			case DR16DownToUpId:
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

/*ң���������жϻص�����*/
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
	if (huart->Instance == USART1)
	{
		//Hipnuc_Event_Callback(&Hip,Size);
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
		VTM_Event_Callback(&VTM, Size);
	}
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
	if (huart->Instance == USART3)
	{
		RC_Link_OnDR16UartErrFromISR(&RC_Link);
		Remote_Restart_DMA();
	}
	else if (huart->Instance == USART6)
	{
		HAL_UART_AbortReceive(&huart6);
		__HAL_UART_CLEAR_OREFLAG(&huart6);
		__HAL_UART_CLEAR_FEFLAG(&huart6);
		__HAL_UART_CLEAR_NEFLAG(&huart6);
		__HAL_UART_CLEAR_PEFLAG(&huart6);
		Rb_Reset(&VTM.rb);
		HAL_UARTEx_ReceiveToIdle_DMA(&huart6, Vtm_Buffer, VTM_BUFFER_SIZE);
	}
}
