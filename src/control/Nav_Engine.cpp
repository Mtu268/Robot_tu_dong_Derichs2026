#include <Arduino.h>
#include "config/global_sync.h"

extern int subStep;

static float yawRefDeg = 0.0f;
static float navLastLineErr = 0.0f;

void nav_setYawRef(float targetYaw) {
  yawRefDeg = targetYaw;
  Serial.printf("[NAV_ENGINE] Set Yaw Reference to %.1f deg\n", yawRefDeg);
}

bool junction_detect() {
  uint8_t lf = sensor.line[0]; 
  int activeCount = 0;
  
  for (int i = 0; i < 8; i++) {
    if ((lf >> i) & 1) activeCount++;
  }
  
  static bool lastJunctionState = false;
  bool currentJunctionState = (activeCount >= 5);
  
  if (currentJunctionState && !lastJunctionState) {
    lastJunctionState = true;
    return true; 
  }
  
  lastJunctionState = currentJunctionState;
  return false;
}

void nav_followLine(int speed) {
  uint16_t lf = sensor.line[0];
  
  float weightedSum = 0.0f;
  float activeSum = 0.0f;
  for (int i = 0; i < 8; i++) {
    int bitValue = (lf >> i) & 1;
    weightedSum += bitValue * (i - 3.5f);
    activeSum += bitValue;
  }
  
  float lineErr = 0.0f;
  if (activeSum > 0.0f) {
    lineErr = weightedSum / activeSum;
  } else {
    // Chưa thấy vạch: Khóa góc Yaw theo MPU9250 (-yawErr)
    float yawErr = yawRefDeg - sensor.yaw;
    while (yawErr > 180.0f)  yawErr -= 360.0f;
    while (yawErr < -180.0f) yawErr += 360.0f;
    int rotCorrection = constrain((int)(-yawErr * 1.8f), -80, 80);
    cmdMove(0, speed, rotCorrection);
    return;
  }
  
  float steer = params.lineKp * lineErr + params.lineKd * (lineErr - navLastLineErr);
  navLastLineErr = lineErr;
  
  float yawErr = yawRefDeg - sensor.yaw;
  while (yawErr > 180.0f)  yawErr -= 360.0f;
  while (yawErr < -180.0f) yawErr += 360.0f;
  int rotCorrection = constrain((int)(-yawErr * 1.8f), -80, 80);
  
  int vx = constrain((int)(steer * 45), -100, 100);
  int vy = speed;
  int rot = rotCorrection;
  
  cmdMove(vx, vy, rot);
}

bool nav_move_to_virtual_node(float targetX_mm, float targetY_mm, int baseSpeed) {
  float dx = targetX_mm - phys_x;
  float dy = targetY_mm - phys_y;
  float dist_mm = sqrt(dx * dx + dy * dy);

  int minBoleSpeed = 8;
  int currentSpeed = baseSpeed;

  if (dist_mm < 350.0f) {
    float ratio = dist_mm / 350.0f;
    currentSpeed = minBoleSpeed + (int)((baseSpeed - minBoleSpeed) * ratio);
    currentSpeed = constrain(currentSpeed, minBoleSpeed, baseSpeed);
  }

  nav_followLine(currentSpeed);

  static bool frontTriggered = false;

  if (!frontTriggered && junction_detect()) {
    frontTriggered = true;
    Serial.println("[NAV_SPATIAL] Front sensor crossed junction line.");
  }

  uint8_t leftLine  = sensor.line[2];
  uint8_t rightLine = sensor.line[3];
  bool sideTriggered = (((leftLine & 0x3C) != 0) || ((rightLine & 0x3C) != 0));

  if (frontTriggered && (sideTriggered || dist_mm < 20.0f)) {
    cmdBrake();
    frontTriggered = false;

    phys_x = targetX_mm;
    phys_y = targetY_mm;
    
    Serial.printf("[NAV_SPATIAL] Reached Node (%.1f, %.1f)!\n", targetX_mm, targetY_mm);
    return true;
  }

  return false;
}

void runLineFollowing() {
  uint16_t lf = sensor.line[0];
  int speed = constrain(params.baseSpeed, 0, params.maxSpeed); 
  
  static unsigned long lostLineStartMs = 0;
  if (lf == 0) {
    if (lostLineStartMs == 0) {
      lostLineStartMs = millis();
    } else if (millis() - lostLineStartMs > 800) { 
      cmdBrake();
      robotRunning = false;
      currentMode = MODE_IDLE;
      lostLineStartMs = 0;
      return;
    }
    cmdMove(0, speed / 2, 0); 
    return; 
  }
  lostLineStartMs = 0; 

  float w = 0, t = 0;
  for (int i = 0; i < 8; i++) { 
    int b = (lf >> i) & 1; 
    w += b * (i - 3.5f); 
    t += b; 
  }
  float err = (t > 0) ? w / t : 0;
  float steer = params.lineKp * err + params.lineKd * (err - navLastLineErr);
  navLastLineErr = err;
  
  cmdMove(0, speed, constrain((int)(steer * 80), -120, 120));
}

void runObstacle() {
  int speed = constrain(params.baseSpeed, 0, params.maxSpeed); 
  if (sensor.dist[0] > params.obstacleThresh)
    cmdMove(0, speed, 0);
  else
    cmdMove((sensor.dist[2] > sensor.dist[3]) ? -speed : speed, 0, 0);
}