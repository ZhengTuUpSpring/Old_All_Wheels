#ifndef DM4310HANDLER_H
#define DM4310HANDLER_H

#include "DM_Motor_bsp.h"
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"
#include "PID.h"
#include "VTM03_Handler.h"

typedef struct
{
	DM_Motor_Handle_t dm;
	Pid_t pid;
} DM_4310_Handle_t;

bool DM_4310_Init(DM_4310_Handle_t *dm_4310);
bool DM_4310_Modify(DM_4310_Handle_t *dm_4310);
void DM_Motor_Reso_Data(DM_Motor_Handle_t *dm, uint8_t *can_rx_buf);
void DM_4310_Agl_LoopControl(DM_4310_Handle_t *dm_4310, float real, float angle);
void DM_4310_Agl_Vel_LoopControl(DM_4310_Handle_t *dm_4310, float real, float exp, float vel);
/* 与 GM6020 版 Pitch_Control 同签名，供 StartPitchTask 直接替换，避免与 GM6020 同名函数链接冲突 */
bool DM_4310_Pitch_Control(DM_4310_Handle_t *dm4310, int16_t speed, float angle_diff, bool auto_flag, bool auto_new_frame);

#endif
