#pragma once
#include <Arduino.h>
#include "config/global_sync.h"

// --- KHAI BÁO NGUYÊN MẪU HÀM ĐỘNG HỌC NGƯỢC (CHỈ KHAI BÁO, KHÔNG CHỨA THÂN HÀM) ---
void kinematics_inverse(int vx, int vy, int w, float& fl, float& fr, float& rl, float& rr);

// --- CÁC TÁC VỤ ĐIỀU KHIỂN ĐỘNG CƠ ---
void motor_control_task(void* pv);