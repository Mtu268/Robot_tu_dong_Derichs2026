#pragma once
#include <Arduino.h>

bool imu_init();
void imu_read_task(void* pv);
void imu_reset_yaw();