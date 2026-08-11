#pragma once
#include <Arduino.h>

void resetDispensedBallCount();
bool io_expander_init();
void io_expander_task(void* pv);