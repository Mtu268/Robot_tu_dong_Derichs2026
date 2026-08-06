#pragma once
#include <Arduino.h>

// API điều khiển thiết bị ngoại vi đồng nhất
void setRelay(int channel, bool state);
void setServo(int channel, int angle);