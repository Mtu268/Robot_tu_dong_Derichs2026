#pragma once
#include <Arduino.h>

void sendToMega(String cmd);
void parseMegaHighSpeedData(String raw);
void uart_task(void* pv);