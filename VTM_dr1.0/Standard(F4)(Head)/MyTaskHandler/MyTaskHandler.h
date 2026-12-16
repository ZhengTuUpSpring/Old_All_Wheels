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
#include "DM_Motor_Handler.h"
#include "M2006_Bsp.h"
#include "usart.h"
#include "Remote.h"
#include "RC_Link.h"
#include "VTM03_Handler.h"
#include "Auto_Launch.h"
#include "FireLimit.h"

#define ChassisLeftFront_Event_Bit 0B00000001
#define ChassisRightFront_Event_Bit 0B00000010
#define ChassisRightRear_Event_Bit 0B00000100
#define ChassisLeftRear_Event_Bit 0B00001000

#define Chassis_Event_Bit 0B00001111

#define VTM_Head_Bit 0B00000001
#define VTM_Tail_Bit 0B00000010

#define VTMEvent_Bit 0B00000011

void MyTaskInit(void);

#endif