#include "behavior/Auto_PID_Tune.h"
#include "config/global_sync.h"

static float peakCCWYawRate = 0.0f;
static float peakCWYawRate = 0.0f;
static float shakeMaxAmplitude = 0.0f;
static float startingYaw = 0.0f;
static unsigned long calibStepTimer = 0;

static float currentYawDelta = 0.0f;
static float currentShakeAmp = 0.0f;

void calib_begin() {
  calibState = CALIB_SPIN_LEFT;
  calibStartMs = millis();
  calibStepTimer = millis();
  peakCCWYawRate = 0.0f;
  peakCWYawRate = 0.0f;
  shakeMaxAmplitude = 0.0f;
  startingYaw = sensor.yaw;
  currentYawDelta = 0.0f;
  currentShakeAmp = 0.0f;
  Serial.println("[AUTO_CALIB] Khởi động tiến trình...");
}

bool calib_isActive() {
  return calibState != CALIB_IDLE;
}

void calib_update() {
  if (!calib_isActive()) return;
  unsigned long elapsed = millis() - calibStepTimer;

  switch (calibState) {
    case CALIB_SPIN_LEFT: {
      cmdMove(0, 0, 25); 
      float rate = sensor.yaw - startingYaw;
      if (rate > peakCCWYawRate) peakCCWYawRate = rate;
      currentYawDelta = rate; 

      if (elapsed > 800) {
        cmdBrake();
        delay(100); 
        calibState = CALIB_SPIN_RIGHT;
        calibStepTimer = millis();
        startingYaw = sensor.yaw;
      }
      break;
    }

    case CALIB_SPIN_RIGHT: {
      cmdMove(0, 0, -25); 
      float rate = startingYaw - sensor.yaw;
      if (rate > peakCWYawRate) peakCWYawRate = rate;
      currentYawDelta = rate; 

      if (elapsed > 800) {
        cmdBrake();
        delay(100); 
        calibState = CALIB_SPIN_SHAKE;
        calibStepTimer = millis();
        startingYaw = sensor.yaw;
      }
      break;
    }

    case CALIB_SPIN_SHAKE: {
      int interval = elapsed / 200;
      int sub_elapsed = elapsed % 200;
      int direction = (interval % 2 == 0) ? 1 : -1;

      if (sub_elapsed < 120) {
        cmdMove(0, 0, direction * 25); 
      } else {
        cmdBrake();
      }

      if (elapsed >= 1200) {
        cmdBrake();
        calibState = CALIB_COMPUTE;
        calibStepTimer = millis();
      }

      float amp = abs(sensor.yaw - startingYaw);
      if (amp > shakeMaxAmplitude) shakeMaxAmplitude = amp;
      currentShakeAmp = amp; 
      break;
    }

    case CALIB_COMPUTE: {
      float responseIndex = (peakCCWYawRate + peakCWYawRate) / 2.0f;
      if (responseIndex < 5.0f) responseIndex = 5.0f; 

      float calculated_kp = 1.6f * (12.0f / (shakeMaxAmplitude > 0.1f ? shakeMaxAmplitude : 1.0f));
      float calculated_ki = calculated_kp * 0.08f;

      params.kp = constrain(calculated_kp, 0.40f, 3.50f);
      params.ki = constrain(calculated_ki, 0.01f, 0.40f);
      params.kd = 0.0f; 

      saveParams(); 
      calibState = CALIB_ENDED;
      calibStepTimer = millis();
      break;
    }

    case CALIB_ENDED: break;
    default: break;
  }
}

void calib_handleBtn(int delta, bool sel, bool bk) {
  if (bk || (sel && calibState == CALIB_ENDED)) {
    cmdBrake();
    calibState = CALIB_IDLE;
  }
}

void calib_updateLCD() {
  char buf[21];
  lcdLine(0, "=== AUTO PID CALIB ===");
  
  switch (calibState) {
    case CALIB_IDLE:
      lcdLine(1, "System Idle         ");
      lcdLine(2, "                    ");
      lcdLine(3, "                    ");
      break;
    case CALIB_SPIN_LEFT:
      lcdLine(1, "Step 1/3: Spin Left ");
      snprintf(buf, 21, "Yaw Delta: %5.1f    ", currentYawDelta);
      lcdLine(2, buf);
      lcdLine(3, "[STOP] to Escape    ");
      break;
    case CALIB_SPIN_RIGHT:
      lcdLine(1, "Step 2/3: Spin Right");
      snprintf(buf, 21, "Yaw Delta: %5.1f    ", currentYawDelta);
      lcdLine(2, buf);
      lcdLine(3, "[STOP] to Escape    ");
      break;
    case CALIB_SPIN_SHAKE:
      lcdLine(1, "Step 3/3: Gym Shake ");
      snprintf(buf, 21, "Amplitude: %5.1f    ", currentShakeAmp);
      lcdLine(2, buf);
      lcdLine(3, "[STOP] to Escape    ");
      break;
    case CALIB_COMPUTE:
      lcdLine(1, "Computing Gains...  ");
      lcdLine(2, "Please wait...      ");
      lcdLine(3, "                    ");
      break;
    case CALIB_ENDED:
      snprintf(buf, 21, "Kp Motor: %6.3f     ", params.kp);
      lcdLine(1, buf);
      snprintf(buf, 21, "Ki Motor: %6.3f     ", params.ki);
      lcdLine(2, buf);
      lcdLine(3, "[BACK] to main menu ");
      break;
  }
}