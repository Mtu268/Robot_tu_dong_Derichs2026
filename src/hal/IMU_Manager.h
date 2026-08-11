#pragma once
#include <Arduino.h>

bool imu_init();
void imu_read_task(void* pv);
void resetIMUToZero();