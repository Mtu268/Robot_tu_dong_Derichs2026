#pragma once
#include "config/global_sync.h"

#define MEGA_RX     16
#define MEGA_TX     17
#define MEGA_BAUD   115200

void uart_init();
void uart_task(void* pv);