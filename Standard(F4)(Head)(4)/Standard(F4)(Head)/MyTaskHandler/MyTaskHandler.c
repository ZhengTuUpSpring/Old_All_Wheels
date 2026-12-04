#include "MyTaskHandler.h"
#include "string.h"

extern osThreadId_t LaunchTaskHandle;
extern osThreadId_t PitchTaskHandle;
extern osThreadId_t VTMTaskHandle;
extern osThreadId_t UartRecvTaskHandle;

extern M2006_Handle_t Driver;
extern M3508_SinRing_t Trigger[2];
extern DM_4310_Handle_t DM_4310;   /* 达妙 pitch 电机 */

VTM_Handle_t VTM;
uint8_t Vtm_Buffer[VTM_BUFFER_SIZE] = {0};

/* 底板转发的 DR16 数据（独立缓存，与本地 USART6 的 VTM 做仲裁） */
static VTM_Data_t VTM_DR16;
static VTM_Data_Flag_t VTM_DR16_Flag;
static VTM_Data_LastStatus_t VTM_DR16_Last;
static volatile uint32_t DR16_LastTick = 0U;

/* CAN2 接收 0x410(head 8B) + 0x411(tail 7B) 组帧缓冲，凑满 15 字节后解析 */
static uint8_t DR16_Can_Buf[15] = {0};

static bool DR16_IsOnline(void)
{
    return (DR16_LastTick != 0U) && ((HAL_GetTick() - DR16_LastTick) <= 200U);
}

/* 翻转沿检测：与 VTM03_Handler.c 的 flag_process 一致 */
static void dr16_flag_process(bool status, bool *last, bool *flag)
{
    if (status && !*last)      { *flag = !*flag; *last = true; }
    else if (!status && *last) { *last = false; }
}

/* 解析底板转发的 15 字节 DR16 帧（格式见底板 RC_To_Head_VTM） */
static void DR16_VTM_Parse(uint8_t *buf)
{
    VTM_Data_t *d = &VTM_DR16;
    d->rc_ch0 = (int16_t)(((buf[0]) | (buf[1] << 8)) & 0x07FF) - VTM_Mid_Value;
    d->rc_ch1 = (int16_t)(((buf[1] >> 3) | (buf[2] << 5)) & 0x07FF) - VTM_Mid_Value;
    d->rc_ch2 = (int16_t)(((buf[2] >> 6) | (buf[3] << 2) | (buf[4] << 10)) & 0x07FF) - VTM_Mid_Value;
    d->rc_ch3 = (int16_t)(((buf[4] >> 1) | (buf[5] << 7)) & 0x07FF) - VTM_Mid_Value;
    d->rc_s1 = (buf[5] >> 4) & 0x03;
    d->rc_stop = (buf[5] >> 6) & 0x01;
    d->rc_left_key = (buf[5] >> 7) & 0x01;
    d->rc_right_key = buf[6] & 0x01;
    d->rc_pause_button = (int16_t)(((buf[6] >> 1) | (buf[7] << 7)) & 0x07FF) - VTM_Mid_Value;
    d->rc_trigger = (buf[7] >> 4) & 0x01;
    d->mouse_x = (int16_t)(buf[8] | buf[9] << 8);
    d->mouse_y = (int16_t)(buf[10] | buf[11] << 8);
    d->mouse_z = 0;
    d->mouse_left  = buf[12] & 0x03;
    d->mouse_right = (buf[12] >> 2) & 0x03;
    d->mouse_mid   = (buf[12] >> 4) & 0x03;
    d->kb_w = buf[13] & 0x01;  d->kb_s = (buf[13] >> 1) & 0x01;
    d->kb_a = (buf[13] >> 2) & 0x01;  d->kb_d = (buf[13] >> 3) & 0x01;
    d->kb_shift = (buf[13] >> 4) & 0x01;  d->kb_ctrl = (buf[13] >> 5) & 0x01;
    d->kb_q = (buf[13] >> 6) & 0x01;  d->kb_e = (buf[13] >> 7) & 0x01;
    d->kb_r = buf[14] & 0x01;  d->kb_f = (buf[14] >> 1) & 0x01;
    d->kb_g = (buf[14] >> 2) & 0x01;  d->kb_z = (buf[14] >> 3) & 0x01;
    d->kb_x = (buf[14] >> 4) & 0x01;  d->kb_c = (buf[14] >> 5) & 0x01;
    d->kb_v = (buf[14] >> 6) & 0x01;  d->kb_b = (buf[14] >> 7) & 0x01;

    dr16_flag_process(d->rc_stop,      &VTM_DR16_Last.last_rc_stop_status,      &VTM_DR16_Flag.rc_stop_flag);
    dr16_flag_process(d->rc_left_key,  &VTM_DR16_Last.last_rc_left_key_status,  &VTM_DR16_Flag.rc_left_key_flag);
    dr16_flag_process(d->rc_right_key, &VTM_DR16_Last.last_rc_right_key_status, &VTM_DR16_Flag.rc_right_key_flag);
    dr16_flag_process(d->rc_trigger,   &VTM_DR16_Last.last_rc_trigger_status,   &VTM_DR16_Flag.rc_trigger_flag);
    dr16_flag_process(d->mouse_left,   &VTM_DR16_Last.last_mouse_left_status,   &VTM_DR16_Flag.mouse_left_flag);
    dr16_flag_process(d->mouse_right,  &VTM_DR16_Last.last_mouse_right_status,  &VTM_DR16_Flag.mouse_right_flag);
    dr16_flag_process(d->mouse_mid,    &VTM_DR16_Last.last_mouse_mid_status,    &VTM_DR16_Flag.mouse_mid_flag);

    DR16_LastTick = HAL_GetTick();
}

/* 当前控制源：DR16 在线时用转发数据，否则用本地 USART6 的 VTM */
static VTM_Data_t *ActiveData(void)     { return DR16_IsOnline() ? &VTM_DR16 : &VTM.data; }
static VTM_Data_Flag_t *ActiveFlag(void){ return DR16_IsOnline() ? &VTM_DR16_Flag : &VTM.data_flag; }

/* pitch 已改用达妙 4310（全局变量 DM_4310 定义在 DM_Motor_Handler.c），不再用 GM6020 的 pitch 句柄 */

Auto_Launch_t Auto;
Fire_Limit_t fire;

void MyTaskInit(void)
{
	/* 清空 DR16 转发缓存，上电默认走本地 USART6 的 VTM */
	memset(&VTM_DR16, 0, sizeof(VTM_DR16));
	memset(&VTM_DR16_Flag, 0, sizeof(VTM_DR16_Flag));
	memset(&VTM_DR16_Last, 0, sizeof(VTM_DR16_Last));
	memset(DR16_Can_Buf, 0, sizeof(DR16_Can_Buf));
	DR16_LastTick = 0U;

	Trigger_Init(&Trigger[0]);
	DM_4310_Init(&DM_4310);   /* pitch 达妙电机：初始化结构体与位置环 PID */
	M2006_Handle_Init(&Driver);
	CAN_Init();
}

void StartLaunchTask(void *argument)
{
	Auto_Launch_Init(&Auto);
	Fire_limit_Init(&fire);
	for (;;)
	{
		VTM_Data_t *d = ActiveData();
		VTM_Data_Flag_t *f = ActiveFlag();
		FireLimit_Control(&fire, 0);
		if (d->mouse_mid)
		{
			bool flag = false;
			if (d->mouse_right || Auto.shoot)
			{
				if(d->mouse_left)
				{
					flag = true;
				}

			}
			if (fire.q_flag)
			{
				flag = false;
			}
			Launch_Control(&Trigger[0], &Driver, true, flag);
		}
		else
		{
			bool flag = false;
			if (d->rc_trigger || d->mouse_left)
			{
				flag = true;
			}
			if (fire.q_flag)
			{
				flag = false;
			}

			Launch_Control(&Trigger[0], &Driver, f->rc_right_key_flag + d->mouse_right, flag);
		}
		vTaskDelay(pdMS_TO_TICKS(2));
	}
}

void StartPitchTask(void *argument)
{
	/* pitch 改用达妙 4310：调度器起来后先写速度环参数并使能电机
	 * （DM_4310_Modify 内含 vTaskDelay，不能放到 MyTaskInit 的调度前阶段） */
	DM_4310_Modify(&DM_4310);

	/* 等第一条达妙 CAN 反馈，确保 dm.Position 有效后再进位置闭环 */
	xTaskNotifyWait(0x00000000, 0xFFFFFFFF, NULL, portMAX_DELAY);
	for (;;)
	{
		VTM_Data_t *d = ActiveData();
		VTM_Data_Flag_t *f = ActiveFlag();
		if (d->mouse_mid || f->rc_left_key_flag)
		{
			DM_4310_Pitch_Control(&DM_4310, d->rc_ch1 + d->mouse_y * 5, Auto.Pitch, Auto.flag);
		}
		else
		{
			DM_4310_Pitch_Control(&DM_4310, d->rc_ch1 + d->mouse_y * 5, 0, 0);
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
		VTM_Recv_Process(&VTM);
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
			case Trigger1Id:
				M3508_Data_Resolving(&Trigger[0].m3508, Can1_Rx_Buf);
				break;
			case Trigger2Id:
				M3508_Data_Resolving(&Trigger[1].m3508, Can1_Rx_Buf);
				break;
			case DriverId:
				M2006_Data_Resolving(&Driver.m2006, Can1_Rx_Buf);
				break;
			case DM_MotorFBId + DM_MotorId:   /* 达妙 4310 pitch 反馈帧 */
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
			case DR162HeadId:
				memcpy(DR16_Can_Buf, Can2_Rx_Buf, 8);   /* 前 8 字节：通道/拨杆 */
				break;
			case DR162TailId:
				memcpy(DR16_Can_Buf + 8, Can2_Rx_Buf, 7); /* 后 7 字节：鼠标/键盘 */
				DR16_VTM_Parse(DR16_Can_Buf);              /* 一帧到齐，解析并刷新在线时间戳 */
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
	}
	else if (huart->Instance == USART6)
	{
		VTM_Event_Callback(&VTM, Size);
	}
}
