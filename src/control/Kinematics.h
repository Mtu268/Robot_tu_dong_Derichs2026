#pragma once
#include "config/global_sync.h"

// Chuyển đổi vận tốc mong muốn (vx, vy, w) sang RPM cho 4 bánh xe
void kinematics_inverse(int vx, int vy, int w, float& fl, float& fr, float& rl, float& rr);
