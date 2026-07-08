#pragma once
#include <Arduino.h>

// --- KHỞI TẠO VÀ ĐĂNG KÝ TÁC VỤ CHO 2 CHIP PCF8574 ---
bool io_expander_init();
void io_expander_task(void* pv);