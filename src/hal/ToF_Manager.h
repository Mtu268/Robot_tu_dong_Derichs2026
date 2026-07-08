#pragma once
#include "config/global_sync.h"

bool tof_init();
void tof_read_f_task(void* pv);
void tof_read_b_task(void* pv);
void tof_read_l_task(void* pv);
void tof_read_r_task(void* pv);
