#pragma once
#include "config/global_sync.h"

#define ENC_A       18
#define ENC_B       19
#define ENC_BTN     23

void encoder_init();
void encoder_task(void* pv);
