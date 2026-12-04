#ifndef GM6020_HANDLER_H
#define GM6020_HANDLER_H

#include "GM6020.h"
#include "CanHandler.h"

bool Pitch_Init(gm6020_handle_t *gm6020);
bool Pitch_Control(gm6020_handle_t *gm6020, int16_t speed, float angle_diff, bool auto_flag);
bool Pitch_Pid_Debug(gm6020_handle_t *gm6020, bool sw1, bool sw2);

#endif