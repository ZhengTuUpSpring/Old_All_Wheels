#ifndef GM6020_HANDLER_H
#define GM6020_HANDLER_H

#include "GM6020.h"
#include "CanHandler.h"

bool Gimbal_Init(gm6020_handle_t *gm6020);
void Gimbal_Reset(gm6020_handle_t *gm6020, float coordinate_angle, bool imu_online);
bool Gimbal_Control(gm6020_handle_t *gm6020, float coordinate_angle, int16_t speed, uint8_t sw, float angle_diff, bool auto_flag, bool auto_new_frame);

#endif