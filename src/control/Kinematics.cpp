#include "control/Kinematics.h"
#include "config/global_sync.h"

void kinematics_inverse(int vx, int vy, int w, float& fl, float& fr, float& rl, float& rr) {
  // Tính toán vận tốc dài mong muốn cho từng bánh xe (cm/s)
  float fl_cms = (float)(vy + vx - w);
  float fr_cms = (float)(vy - vx + w);
  float rl_cms = (float)(vy - vx - w);
  float rr_cms = (float)(vy + vx + w);

  // Quy đổi vận tốc từ cm/s sang RPM vòng/phút dựa vào hệ số cơ học cơ sở
  fl = fl_cms * CMS_TO_RPM_FACTOR;
  fr = fr_cms * CMS_TO_RPM_FACTOR;
  rl = rl_cms * CMS_TO_RPM_FACTOR;
  rr = rr_cms * CMS_TO_RPM_FACTOR;
}