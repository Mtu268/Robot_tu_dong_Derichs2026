#include <Arduino.h>
#include "config/global_sync.h"

static float yawRefDeg = 0.0f;

void nav_setYawRef(float targetYaw) {
  yawRefDeg = targetYaw;
  Serial.printf("[NAV_ENGINE] Target Yaw set to %.1f deg\n", yawRefDeg);
}

void nav_followLine(int speed) {
  float yawErr = yawRefDeg - sensor.yaw;
  while (yawErr > 180.0f)  yawErr -= 360.0f;
  while (yawErr < -180.0f) yawErr += 360.0f;
  
  // Normalized rotation w > 0 turns Right, w < 0 turns Left
  int rotCorrection = constrain((int)(yawErr * 2.0f), -80, 80);
  cmdMove(0, speed, rotCorrection);
}