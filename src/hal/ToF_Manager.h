#pragma once
#include <Arduino.h>

bool tcaSelect(uint8_t ch);
void i2c_bus_clear();
bool init_single_sensor(int i);
bool tof_init();
void read_single_tof(int idx, uint8_t tcaCh);
void tof_read_task(void* pv);