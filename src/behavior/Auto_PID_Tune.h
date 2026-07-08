#pragma once
#include "config/global_sync.h"

void calib_begin();
bool calib_isActive();
void calib_update();
void calib_handleBtn(int delta, bool sel, bool bk);
void calib_updateLCD();