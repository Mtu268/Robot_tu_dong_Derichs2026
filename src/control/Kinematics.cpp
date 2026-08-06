#include "control/Kinematics.h"
#include "config/global_sync.h"

void kinematics_inverse(int vx, int vy, int w, float& fl, float& fr, float& rl, float& rr) {
  float fl_cms = (float)(vy + vx - w);
  float fr_cms = (float)(vy - vx + w);
  float rl_cms = (float)(vy - vx - w);
  float rr_cms = (float)(vy + vx + w);

  fl = fl_cms * CMS_TO_RPM_FACTOR;
  fr = fr_cms * CMS_TO_RPM_FACTOR;
  rl = rl_cms * CMS_TO_RPM_FACTOR;
  rr = rr_cms * CMS_TO_RPM_FACTOR;
}