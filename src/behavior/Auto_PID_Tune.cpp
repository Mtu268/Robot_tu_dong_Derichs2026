#include "Auto_PID_Tune.h"
#include "../config/global_sync.h"

// Các biến lưu trữ nội bộ của tiến trình calib
static float peakCCWYawRate = 0.0f;
static float peakCWYawRate = 0.0f;
static float shakeMaxAmplitude = 0.0f;
static float startingYaw = 0.0f;
static unsigned long calibStepTimer = 0;

void calib_begin() {
  calibState = CALIB_SPIN_LEFT;
  calibStartMs = millis();
  calibStepTimer = millis();
  peakCCWYawRate = 0.0f;
  peakCWYawRate = 0.0f;
  shakeMaxAmplitude = 0.0f;
  startingYaw = sensor.yaw;

  lcdLine(0, "=== AUTO PID CALIB ===");
  lcdLine(1, "Step 1/3: Spin Left ");
  lcdLine(2, "Measuring CCW Rate  ");
  lcdLine(3, "[STOP] to Escape    ");
}

bool calib_isActive() { 
  return calibState != CALIB_IDLE; 
}

void calib_update() {
  if (!calib_isActive()) return;
  unsigned long elapsed = millis() - calibStepTimer;
  char buf[21];

  switch (calibState) {
    case CALIB_SPIN_LEFT: {
      cmdMove(0, 0, 25); // CCW Spin gentle
      float rate = sensor.yaw - startingYaw;
      if (rate > peakCCWYawRate) peakCCWYawRate = rate;

      lcdLine(1, "Step 1/3: Spin Left");
      snprintf(buf, 21, "Yaw Delta: %5.1f", rate);
      lcdLine(2, buf);

      if (elapsed > 800) {
        cmdBrake();
        delay(200);
        calibState = CALIB_SPIN_RIGHT;
        calibStepTimer = millis();
        startingYaw = sensor.yaw;
      }
      break;
    }

    case CALIB_SPIN_RIGHT: {
      cmdMove(0, 0, -25); // CW Spin gentle
      float rate = startingYaw - sensor.yaw;
      if (rate > peakCWYawRate) peakCWYawRate = rate;

      lcdLine(1, "Step 2/3: Spin Right");
      snprintf(buf, 21, "Yaw Delta: %5.1f", rate);
      lcdLine(2, buf);

      if (elapsed > 800) {
        cmdBrake();
        delay(200);
        calibState = CALIB_SPIN_SHAKE;
        calibStepTimer = millis();
        startingYaw = sensor.yaw;
      }
      break;
    }

    case CALIB_SPIN_SHAKE: {
      if (elapsed < 200)       cmdMove(0, 0, 30);
      else if (elapsed < 400)  cmdMove(0, 0, -30);
      else if (elapsed < 600)  cmdMove(0, 0, 30);
      else if (elapsed < 800)  cmdMove(0, 0, -30);
      else if (elapsed < 1000) cmdMove(0, 0, 30);
      else if (elapsed < 1200) cmdMove(0, 0, -30);
      else {
        cmdBrake();
        calibState = CALIB_COMPUTE;
        calibStepTimer = millis();
      }

      float amp = abs(sensor.yaw - startingYaw);
      if (amp > shakeMaxAmplitude) shakeMaxAmplitude = amp;

      lcdLine(1, "Step 3/3: Gym Shake ");
      snprintf(buf, 21, "Amplitude: %5.1f", amp);
      lcdLine(2, buf);
      break;
    }

    case CALIB_COMPUTE: {
      float calculated_kp = 1.6f * (12.0f / shakeMaxAmplitude);
      float calculated_ki = calculated_kp * 0.08f;

      params.kp = constrain(calculated_kp, 0.40f, 3.50f);
      params.ki = constrain(calculated_ki, 0.01f, 0.40f);
      params.kd = 0.0f; 

      saveParams(); 

      calibState = CALIB_ENDED;
      calibStepTimer = millis();
      break;
    }

    case CALIB_ENDED: {
      lcdLine(0, "=== CALIB DONE ===");
      snprintf(buf, 21, "Kp Motor: %6.3f", params.kp);
      lcdLine(1, buf);
      snprintf(buf, 21, "Ki Motor: %6.3f", params.ki);
      lcdLine(2, buf);
      lcdLine(3, "[BACK] to main menu");
      break;
    }
    
    default:
      break;
  }
}

void calib_handleBtn(int delta, bool sel, bool bk) {
  if (bk || (sel && calibState == CALIB_ENDED)) {
    cmdBrake();
    calibState = CALIB_IDLE;
  }
}

void calib_updateLCD() {
  // Được vẽ trực tiếp thời gian thực trong calib_update()
}