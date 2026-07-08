#include "config/global_sync.h"
#include "NavMap.h"

// Biến lưu trữ sai số đường line của chu kỳ trước đó
static float lastLineErr = 0;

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
  float steer = params.lineKp * err + params.lineKd * (err - lastLineErr);
  lastLineErr = err;
  
  cmdMove(0, speed, constrain((int)(steer * 80), -120, 120));
}

void runObstacle() {
  int speed = constrain(params.baseSpeed, 0, params.maxSpeed); 
  if (sensor.dist[0] > params.obstacleThresh) {
    cmdMove(0, speed, 0);
  } else {
    cmdMove((sensor.dist[2] > sensor.dist[3]) ? -speed : speed, 0, 0);
  }
}