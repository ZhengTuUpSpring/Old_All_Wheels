#ifndef MYTASKHANDLER_H
#define MYTASKHANDLER_H

#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"
#include "event_groups.h"
#include "arm_math.h"
#include "CanHandler.h"
#include "M3508Handler.h"
#include "GM6020_Handler.h"
#include "usart.h"
#include "Remote.h"
#include "Hipnuc.h"
#include "Judging_System_Handler.h"
#include "Power_Control.h"
#include "VTM03.h"
#include "Auto_Launch.h"

#define ChassisLeftFront_Event_Bit  0B00000001
#define ChassisRightFront_Event_Bit 0B00000010
#define ChassisRightRear_Event_Bit  0B00000100
#define ChassisLeftRear_Event_Bit   0B00001000

#define Chassis_Event_Bit           0B00001111

#define VTM_Head_Bit                0B00000001
#define VTM_Tail_Bit                0B00000010

#define VTMEvent_Bit                0B00000011

/* 控制源诊断：
 * VTM_LastTick/VTM_FrameCount 在成功解析一帧完整 VTM03 数据时更新。
 * 调试器里看 VTM_FrameCount 是否递增，即可不拆机判断 CAN2 上有没有 VTM 帧。 */
extern volatile uint32_t VTM_LastTick;
extern volatile uint32_t VTM_FrameCount;
bool VTM_IsOnline(void);

/* 当前实际控制源：0=两路都离线(停车) 1=DR16(优先) 2=VTM */
uint8_t Control_Source(void);

void MyTaskInit(void);

#endif