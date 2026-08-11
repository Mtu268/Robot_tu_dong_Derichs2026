#include "behavior/Auton_Strategies.h"
#include "behavior/Auton_Manager.h"
#include "config/global_sync.h"
#include "hal/Peripheral_Bridge.h"
#include "hal/IO_Expander.h"

int testMotorActiveWheel = 0; // 0: None, 1: FL, 2: FR, 3: RL, 4: RR
static int testMotorPhase = 0;
static unsigned long testMotorTimerMs = 0;

static int dispenseSubStep = 0;
static unsigned long dispenseTimerMs = 0;

static int receiveSubStep = 0;
static unsigned long receiveTimerMs = 0;

void auton_resetDispenseState() {
  dispenseSubStep = 0;
  dispenseTimerMs = 0;
}

bool auton_processDispenseBall(int targetCount) {
  switch (dispenseSubStep) {
    case 0:
      setServo(0, 0);                  // Close discharge door
      setServo(1, 180);                // Start roller drive
      setRuloSpeed(params.ruloSpeed);  
      dispenseTimerMs = millis();
      dispenseSubStep = 1;
      break;

    case 1:
      setRuloSpeed(params.ruloSpeed);
      setServo(1, 180);
      if (millis() - dispenseTimerMs >= 500) {
        resetDispensedBallCount();     
        setServo(0, 90);               // Open discharge door
        dispenseSubStep = 2;
      }
      break;

    case 2:
      setRuloSpeed(params.ruloSpeed);
      setServo(1, 180);
      if (io_ext.dispensedCount >= targetCount) {
        dispenseTimerMs = millis();    
        dispenseSubStep = 3;
      }
      break;

    case 3:
      setRuloSpeed(params.ruloSpeed);
      setServo(1, 180);
      if (millis() - dispenseTimerMs >= 500) {
        setServo(0, 0);                // Close discharge door
        dispenseTimerMs = millis();    
        dispenseSubStep = 4;
      }
      break;

    case 4:
      setRuloSpeed(params.ruloSpeed);
      setServo(1, 180);
      if (millis() - dispenseTimerMs >= 1000) {
        setServo(1, 90);               // Stop roller drive
        setRuloSpeed(0);               
        auton_resetDispenseState();
        return true;                   
      }
      break;
  }
  return false;
}

void auton_resetReceiveState() {
  receiveSubStep = 0;
  receiveTimerMs = 0;
}

bool auton_processReceiveBall() {
  switch (receiveSubStep) {
    case 0:
      setRelay(0, true);               
      setRelay(1, true);               
      setServo(1, 180);                
      receiveSubStep = 1;
      break;

    case 1:
      if (io_ext.ballInHopper) {
        receiveTimerMs = millis();    
        receiveSubStep = 2;
      }
      break;

    case 2:
      if (millis() - receiveTimerMs >= (unsigned long)(params.receiveTimeSec * 1000)) {
        setRelay(0, false);            
        setRelay(1, false);            
        setServo(1, 90);               
        auton_resetReceiveState();
        return true;                   
      }
      break;
  }
  return false;
}

static int getSmoothYawCorrection(float refDeg, bool isTurningInPlace = false) {
  float err = refDeg - sensor.yaw;
  while (err > 180.0f)  err -= 360.0f;
  while (err < -180.0f) err += 360.0f;

  if (fabs(err) <= 1.0f) return 0;

  float targetW = err * (params.kp * 2.2f);
  int mag = (int)fabs(targetW);

  if (isTurningInPlace) {
    // Boost final turn phase torque for turning in place so it won't stall near 90 deg
    if (mag < 28) mag = 28;
    int sign = (targetW >= 0) ? 1 : -1;
    return constrain(sign * mag, -90, 90);
  }

  return constrain((int)targetW, -80, 80);
}

// Distance holding: target 20mm with +-10mm deadband (10mm to 30mm window)
static int getDistanceHoldSpeed(uint16_t currentDist, uint16_t targetDist = 20) {
  int err = (int)currentDist - (int)targetDist;
  
  // Deadband window (+-10mm): 10mm to 30mm is considered perfect, zero movement
  if (abs(err) <= 10) return 0;
  
  // Smooth proportional correction starting gently from PWM 15 up to 28
  int sign = (err > 0) ? 1 : -1;
  int effectiveErr = abs(err) - 10; // Starts from 1mm outside deadband
  int spd = 15 + (int)(effectiveErr * 1.0f);
  return sign * constrain(spd, 15, 28);
}

static int chuanStep = 1;
static int chuanSubPhase = 0;
static float chuanStartYaw = 0.0f;
static unsigned long chuanTimerMs = 0;
static unsigned long chuanSubActionTimerMs = 0;

void runProgram_ChuongTrinhChuan() {
  if (!comp_isActive()) {
    chuanStep = 1;
    chuanSubPhase = 0;
    subStep = 1;
    chuanStartYaw = sensor.yaw;
    return;
  }

  // Update step number globally for LCD menu display
  subStep = chuanStep;

  switch (chuanStep) {
    // STEP 1: Straight run -> Brake 400ms -> Turn Right 90 deg
    case 1: {
      int spd = chuanSteps[0].speed;
      unsigned long durationMs = (unsigned long)(chuanSteps[0].timeSec * 1000.0f);

      if (chuanSubPhase == 0) {
        chuanTimerMs = millis();
        chuanStartYaw = sensor.yaw;
        chuanSubPhase = 1;
      }
      else if (chuanSubPhase == 1) {
        if (millis() - chuanTimerMs < durationMs) {
          cmdMove(0, spd, getSmoothYawCorrection(chuanStartYaw));
        } else {
          cmdBrake();
          chuanSubActionTimerMs = millis();
          chuanSubPhase = 2;
        }
      }
      else if (chuanSubPhase == 2) {
        cmdBrake();
        if (millis() - chuanSubActionTimerMs >= 400) {
          chuanStartYaw += 90.0f; // Turn Right 90 deg
          chuanSubPhase = 3;
        }
      }
      else if (chuanSubPhase == 3) {
        float err = chuanStartYaw - sensor.yaw;
        while (err > 180.0f)  err -= 360.0f;
        while (err < -180.0f) err += 360.0f;

        if (fabs(err) > 2.5f) {
          cmdMove(0, 0, getSmoothYawCorrection(chuanStartYaw, true));
        } else {
          cmdBrake();
          chuanStep = 2;
          chuanSubPhase = 0;
        }
      }
      break;
    }

    // STEP 2: Ramp climb -> Stop
    case 2: {
      int spd = chuanSteps[1].speed;
      unsigned long durationMs = (unsigned long)(chuanSteps[1].timeSec * 1000.0f);

      if (chuanSubPhase == 0) {
        chuanTimerMs = millis();
        chuanSubPhase = 1;
      }
      else if (chuanSubPhase == 1) {
        if (millis() - chuanTimerMs < durationMs) {
          cmdMove(0, spd, getSmoothYawCorrection(chuanStartYaw));
        } else {
          cmdBrake();
          chuanSubActionTimerMs = millis();
          chuanSubPhase = 2;
        }
      }
      else if (chuanSubPhase == 2) {
        cmdBrake();
        if (millis() - chuanSubActionTimerMs >= 400) {
          chuanStep = 3;
          chuanSubPhase = 0;
        }
      }
      break;
    }

    // STEP 3: Strafe left -> Stop
    case 3: {
      int spd = chuanSteps[2].speed;
      unsigned long durationMs = (unsigned long)(chuanSteps[2].timeSec * 1000.0f);

      if (chuanSubPhase == 0) {
        chuanTimerMs = millis();
        chuanSubPhase = 1;
      }
      else if (chuanSubPhase == 1) {
        if (millis() - chuanTimerMs < durationMs) {
          cmdMove(-spd, 0, getSmoothYawCorrection(chuanStartYaw));
        } else {
          cmdBrake();
          chuanSubActionTimerMs = millis();
          chuanSubPhase = 2;
        }
      }
      else if (chuanSubPhase == 2) {
        cmdBrake();
        if (millis() - chuanSubActionTimerMs >= 400) {
          chuanStep = 4;
          chuanSubPhase = 0;
        }
      }
      break;
    }

    // STEP 4: Diagonal forward-left -> Slow down <= 100mm -> Stop <= 12mm
    case 4: {
      int spd = chuanSteps[3].speed;

      int vx = -spd;
      int vy = spd;

      uint16_t distLeft  = sensor.dist[2];
      uint16_t distFront = sensor.dist[0];

      if (distLeft <= 100)  vx = -max(spd / 2, 20);
      if (distFront <= 100) vy = max(spd / 2, 20);

      if (distLeft <= 12)  vx = 0;
      if (distFront <= 12) vy = 0;

      if (distLeft <= 12 && distFront <= 12) {
        cmdBrake();
        chuanStep = 5;
        chuanSubPhase = 0;
      } else {
        cmdMove(vx, vy, getSmoothYawCorrection(chuanStartYaw));
      }
      break;
    }

    // STEP 5: Hold front distance 20+-10mm + Strafe right 1s -> Line detect -> Center line -> Dispense 3 balls
    case 5: {
      int spd = chuanSteps[4].speed;

      if (chuanSubPhase == 0) {
        chuanTimerMs = millis();
        chuanSubPhase = 1;
      }
      else if (chuanSubPhase == 1) {
        int vyHold = getDistanceHoldSpeed(sensor.dist[0], 20);
        cmdMove(spd, vyHold, getSmoothYawCorrection(chuanStartYaw));

        // Inverted bitmask: White = 1, Black = 0
        uint8_t blackMask = (~sensor.line[0]) & 0x1F;

        // Must strafe right for at least 1.0s (1000ms) before enabling line detection
        if ((millis() - chuanTimerMs >= 1000) && (blackMask != 0)) {
          chuanSubPhase = 2;
        }
      }
      else if (chuanSubPhase == 2) {
        uint8_t l5 = sensor.line[0];
        uint8_t blackMask = (~l5) & 0x1F;
        int vxAlign = 0;
        int vyAlign = getDistanceHoldSpeed(sensor.dist[0], 20);

        // Center sensor S3 (bit 2 = 0x04) over black line
        if ((blackMask & 0x04) != 0) {
          vxAlign = 0;   // Centered!
        } else if (blackMask & 0x18) {
          vxAlign = -28; // Line to left -> Strafe left with boosted torque
        } else if (blackMask & 0x03) {
          vxAlign = 28;  // Line to right -> Strafe right with boosted torque
        } else {
          vxAlign = 28;  // Line not found yet -> Creep right to locate line
        }

        if (vxAlign == 0 && vyAlign == 0) {
          cmdBrake();
          auton_resetDispenseState();
          chuanSubPhase = 3;
        } else {
          cmdMove(vxAlign, vyAlign, getSmoothYawCorrection(chuanStartYaw));
        }
      }
      else if (chuanSubPhase == 3) {
        cmdMove(0, 0, 0);
        if (auton_processDispenseBall(3)) {
          cmdBrake();
          chuanStep = 6;
          chuanSubPhase = 0;
        }
      }
      break;
    }

    // STEP 6: Strafe right 1s -> Line detect -> Center line
    case 6: {
      int spd = chuanSteps[5].speed;

      if (chuanSubPhase == 0) {
        chuanTimerMs = millis();
        chuanSubPhase = 1;
      }
      else if (chuanSubPhase == 1) {
        cmdMove(spd, 0, getSmoothYawCorrection(chuanStartYaw));
        uint8_t blackMask = (~sensor.line[0]) & 0x1F;

        if ((millis() - chuanTimerMs >= 1000) && (blackMask != 0)) {
          chuanSubPhase = 2;
        }
      }
      else if (chuanSubPhase == 2) {
        uint8_t l5 = sensor.line[0];
        uint8_t blackMask = (~l5) & 0x1F;
        int vxAlign = 0;

        if ((blackMask & 0x04) != 0) {
          vxAlign = 0;
        } else if (blackMask & 0x18) {
          vxAlign = -28;
        } else if (blackMask & 0x03) {
          vxAlign = 28;
        } else {
          vxAlign = 28; // Creep right to locate line
        }

        if (vxAlign == 0) {
          cmdBrake();
          chuanStep = 7;
          chuanSubPhase = 0;
        } else {
          cmdMove(vxAlign, 0, getSmoothYawCorrection(chuanStartYaw));
        }
      }
      break;
    }

    // STEP 7: Reverse straight keeping chuanStartYaw -> Slow down <= 100mm -> Stop <= 12mm -> Receive ball
    case 7: {
      int spd = chuanSteps[6].speed;

      if (chuanSubPhase == 0) {
        int vy = -spd;
        if (sensor.dist[1] <= 100) vy = -max(spd / 2, 20);

        if (sensor.dist[1] <= 12) {
          cmdBrake();
          auton_resetReceiveState();
          chuanSubPhase = 1;
        } else {
          // Drive straight backward maintaining active heading (chuanStartYaw)
          cmdMove(0, vy, getSmoothYawCorrection(chuanStartYaw));
        }
      }
      else if (chuanSubPhase == 1) {
        cmdMove(0, 0, 0);
        if (auton_processReceiveBall()) {
          cmdBrake();
          chuanStep = 8;
          chuanSubPhase = 0;
        }
      }
      break;
    }

    // STEP 8: Drive straight forward -> Slow down <= 100mm -> Stop <= 12mm -> Dispense 3 balls
    case 8: {
      int spd = chuanSteps[7].speed;

      if (chuanSubPhase == 0) {
        int vy = spd;
        if (sensor.dist[0] <= 100) vy = max(spd / 2, 20);

        if (sensor.dist[0] <= 12) {
          cmdBrake();
          auton_resetDispenseState();
          chuanSubPhase = 1;
        } else {
          cmdMove(0, vy, getSmoothYawCorrection(chuanStartYaw));
        }
      }
      else if (chuanSubPhase == 1) {
        cmdMove(0, 0, 0);
        if (auton_processDispenseBall(3)) {
          cmdBrake();
          chuanStep = 9;
          chuanSubPhase = 0;
        }
      }
      break;
    }

    // STEP 9: Hold front distance 20+-10mm + Strafe right 1s -> Line detect -> Center -> Dispense 3 balls
    case 9: {
      int spd = chuanSteps[8].speed;

      if (chuanSubPhase == 0) {
        chuanTimerMs = millis();
        chuanSubPhase = 1;
      }
      else if (chuanSubPhase == 1) {
        int vyHold = getDistanceHoldSpeed(sensor.dist[0], 20);
        cmdMove(spd, vyHold, getSmoothYawCorrection(chuanStartYaw));

        uint8_t blackMask = (~sensor.line[0]) & 0x1F;
        if ((millis() - chuanTimerMs >= 1000) && (blackMask != 0)) {
          chuanSubPhase = 2;
        }
      }
      else if (chuanSubPhase == 2) {
        uint8_t l5 = sensor.line[0];
        uint8_t blackMask = (~l5) & 0x1F;
        int vxAlign = 0;
        int vyAlign = getDistanceHoldSpeed(sensor.dist[0], 20);

        if ((blackMask & 0x04) != 0) {
          vxAlign = 0;
        } else if (blackMask & 0x18) {
          vxAlign = -28;
        } else if (blackMask & 0x03) {
          vxAlign = 28;
        } else {
          vxAlign = 28; // Creep right
        }

        if (vxAlign == 0 && vyAlign == 0) {
          cmdBrake();
          auton_resetDispenseState();
          chuanSubPhase = 3;
        } else {
          cmdMove(vxAlign, vyAlign, getSmoothYawCorrection(chuanStartYaw));
        }
      }
      else if (chuanSubPhase == 3) {
        cmdMove(0, 0, 0);
        if (auton_processDispenseBall(3)) {
          cmdBrake();
          chuanStep = 10;
          chuanSubPhase = 0;
        }
      }
      break;
    }

    // STEP 10: Timed reverse
    case 10: {
      int spd = chuanSteps[9].speed;
      unsigned long durationMs = (unsigned long)(chuanSteps[9].timeSec * 1000.0f);

      if (chuanSubPhase == 0) {
        chuanTimerMs = millis();
        chuanSubPhase = 1;
      }
      else if (chuanSubPhase == 1) {
        if (millis() - chuanTimerMs < durationMs) {
          cmdMove(0, -spd, getSmoothYawCorrection(chuanStartYaw));
        } else {
          cmdBrake();
          chuanStep = 11;
          chuanSubPhase = 0;
        }
      }
      break;
    }

    // STEP 11: Timed strafe right
    case 11: {
      int spd = chuanSteps[10].speed;
      unsigned long durationMs = (unsigned long)(chuanSteps[10].timeSec * 1000.0f);

      if (chuanSubPhase == 0) {
        chuanTimerMs = millis();
        chuanSubPhase = 1;
      }
      else if (chuanSubPhase == 1) {
        if (millis() - chuanTimerMs < durationMs) {
          cmdMove(spd, 0, getSmoothYawCorrection(chuanStartYaw));
        } else {
          cmdBrake();
          chuanStep = 12;
          chuanSubPhase = 0;
        }
      }
      break;
    }

    // STEP 12: Diagonal backward-right -> Slow down <= 100mm -> Stop <= 12mm
    case 12: {
      int spd = chuanSteps[11].speed;

      int vx = spd;
      int vy = -spd;

      uint16_t distRight = sensor.dist[3];
      uint16_t distBack  = sensor.dist[1];

      if (distRight <= 100) vx = max(spd / 2, 20);
      if (distBack <= 100)  vy = -max(spd / 2, 20);

      if (distRight <= 12) vx = 0;
      if (distBack <= 12)  vy = 0;

      if (distRight <= 12 && distBack <= 12) {
        cmdBrake();
        chuanStep = 13;
        chuanSubPhase = 0;
      } else {
        cmdMove(vx, vy, getSmoothYawCorrection(chuanStartYaw));
      }
      break;
    }

    // STEP 13: Hold back distance 20+-10mm + Strafe left 1s -> Line detect -> Center -> Receive ball
    case 13: {
      int spd = chuanSteps[12].speed;

      if (chuanSubPhase == 0) {
        chuanTimerMs = millis();
        chuanSubPhase = 1;
      }
      else if (chuanSubPhase == 1) {
        int vyHold = -getDistanceHoldSpeed(sensor.dist[1], 20);
        cmdMove(-spd, vyHold, getSmoothYawCorrection(chuanStartYaw));

        uint8_t blackMask = (~sensor.line[0]) & 0x1F;
        if ((millis() - chuanTimerMs >= 1000) && (blackMask != 0)) {
          chuanSubPhase = 2;
        }
      }
      else if (chuanSubPhase == 2) {
        uint8_t l5 = sensor.line[0];
        uint8_t blackMask = (~l5) & 0x1F;
        int vxAlign = 0;
        int vyAlign = -getDistanceHoldSpeed(sensor.dist[1], 20);

        if ((blackMask & 0x04) != 0) {
          vxAlign = 0;
        } else if (blackMask & 0x18) {
          vxAlign = -28;
        } else if (blackMask & 0x03) {
          vxAlign = 28;
        } else {
          vxAlign = -28; // Creep left to locate line
        }

        if (vxAlign == 0 && vyAlign == 0) {
          cmdBrake();
          auton_resetReceiveState();
          chuanSubPhase = 3;
        } else {
          cmdMove(vxAlign, vyAlign, getSmoothYawCorrection(chuanStartYaw));
        }
      }
      else if (chuanSubPhase == 3) {
        cmdMove(0, 0, 0);
        if (auton_processReceiveBall()) {
          cmdBrake();
          chuanStep = 14;
          chuanSubPhase = 0;
        }
      }
      break;
    }

    // STEP 14: Drive straight forward -> Slow down <= 100mm -> Stop <= 12mm
    case 14: {
      int spd = chuanSteps[13].speed;

      int vy = spd;
      if (sensor.dist[0] <= 100) vy = max(spd / 2, 20);

      if (sensor.dist[0] <= 12) {
        cmdBrake();
        chuanStep = 15;
        chuanSubPhase = 0;
      } else {
        cmdMove(0, vy, getSmoothYawCorrection(chuanStartYaw));
      }
      break;
    }

    // STEP 15: Hold front distance 20+-10mm + Strafe left 1s -> Line detect -> Center -> Dispense 1 ball
    case 15: {
      int spd = chuanSteps[14].speed;

      if (chuanSubPhase == 0) {
        chuanTimerMs = millis();
        chuanSubPhase = 1;
      }
      else if (chuanSubPhase == 1) {
        int vyHold = getDistanceHoldSpeed(sensor.dist[0], 20);
        cmdMove(-spd, vyHold, getSmoothYawCorrection(chuanStartYaw));

        uint8_t blackMask = (~sensor.line[0]) & 0x1F;
        if ((millis() - chuanTimerMs >= 1000) && (blackMask != 0)) {
          chuanSubPhase = 2;
        }
      }
      else if (chuanSubPhase == 2) {
        uint8_t l5 = sensor.line[0];
        uint8_t blackMask = (~l5) & 0x1F;
        int vxAlign = 0;
        int vyAlign = getDistanceHoldSpeed(sensor.dist[0], 20);

        if ((blackMask & 0x04) != 0) {
          vxAlign = 0;
        } else if (blackMask & 0x18) {
          vxAlign = -28;
        } else if (blackMask & 0x03) {
          vxAlign = 28;
        } else {
          vxAlign = -28; // Creep left
        }

        if (vxAlign == 0 && vyAlign == 0) {
          cmdBrake();
          auton_resetDispenseState();
          chuanSubPhase = 3;
        } else {
          cmdMove(vxAlign, vyAlign, getSmoothYawCorrection(chuanStartYaw));
        }
      }
      else if (chuanSubPhase == 3) {
        cmdMove(0, 0, 0);
        if (auton_processDispenseBall(1)) {
          cmdBrake();
          chuanStep = 16;
          chuanSubPhase = 0;
        }
      }
      break;
    }

    // STEP 16: Hold front distance 20+-10mm + Strafe right 1s -> Line detect -> Center -> Dispense 1 ball
    case 16: {
      int spd = chuanSteps[15].speed;

      if (chuanSubPhase == 0) {
        chuanTimerMs = millis();
        chuanSubPhase = 1;
      }
      else if (chuanSubPhase == 1) {
        int vyHold = getDistanceHoldSpeed(sensor.dist[0], 20);
        cmdMove(spd, vyHold, getSmoothYawCorrection(chuanStartYaw));

        uint8_t blackMask = (~sensor.line[0]) & 0x1F;
        if ((millis() - chuanTimerMs >= 1000) && (blackMask != 0)) {
          chuanSubPhase = 2;
        }
      }
      else if (chuanSubPhase == 2) {
        uint8_t l5 = sensor.line[0];
        uint8_t blackMask = (~l5) & 0x1F;
        int vxAlign = 0;
        int vyAlign = getDistanceHoldSpeed(sensor.dist[0], 20);

        if ((blackMask & 0x04) != 0) {
          vxAlign = 0;
        } else if (blackMask & 0x18) {
          vxAlign = -28;
        } else if (blackMask & 0x03) {
          vxAlign = 28;
        } else {
          vxAlign = 28; // Creep right
        }

        if (vxAlign == 0 && vyAlign == 0) {
          cmdBrake();
          auton_resetDispenseState();
          chuanSubPhase = 3;
        } else {
          cmdMove(vxAlign, vyAlign, getSmoothYawCorrection(chuanStartYaw));
        }
      }
      else if (chuanSubPhase == 3) {
        cmdMove(0, 0, 0);
        if (auton_processDispenseBall(1)) {
          cmdBrake();
          chuanStep = 17;
          chuanSubPhase = 0;
        }
      }
      break;
    }

    // STEP 17: Hold front distance 20+-10mm + Strafe right 1s -> Line detect -> Center -> Dispense 1 ball
    case 17: {
      int spd = chuanSteps[16].speed;

      if (chuanSubPhase == 0) {
        chuanTimerMs = millis();
        chuanSubPhase = 1;
      }
      else if (chuanSubPhase == 1) {
        int vyHold = getDistanceHoldSpeed(sensor.dist[0], 20);
        cmdMove(spd, vyHold, getSmoothYawCorrection(chuanStartYaw));

        uint8_t blackMask = (~sensor.line[0]) & 0x1F;
        if ((millis() - chuanTimerMs >= 1000) && (blackMask != 0)) {
          chuanSubPhase = 2;
        }
      }
      else if (chuanSubPhase == 2) {
        uint8_t l5 = sensor.line[0];
        uint8_t blackMask = (~l5) & 0x1F;
        int vxAlign = 0;
        int vyAlign = getDistanceHoldSpeed(sensor.dist[0], 20);

        if ((blackMask & 0x04) != 0) {
          vxAlign = 0;
        } else if (blackMask & 0x18) {
          vxAlign = -28;
        } else if (blackMask & 0x03) {
          vxAlign = 28;
        } else {
          vxAlign = 28; // Creep right
        }

        if (vxAlign == 0 && vyAlign == 0) {
          cmdBrake();
          auton_resetDispenseState();
          chuanSubPhase = 3;
        } else {
          cmdMove(vxAlign, vyAlign, getSmoothYawCorrection(chuanStartYaw));
        }
      }
      else if (chuanSubPhase == 3) {
        cmdMove(0, 0, 0);
        if (auton_processDispenseBall(1)) {
          cmdBrake();
          chuanStep = 18;
          chuanSubPhase = 0;
        }
      }
      break;
    }

    // STEP 18: Timed reverse -> Finish
    case 18: {
      int spd = chuanSteps[17].speed;
      unsigned long durationMs = (unsigned long)(chuanSteps[17].timeSec * 1000.0f);

      if (chuanSubPhase == 0) {
        chuanTimerMs = millis();
        chuanSubPhase = 1;
      }
      else if (chuanSubPhase == 1) {
        if (millis() - chuanTimerMs < durationMs) {
          cmdMove(0, -spd, getSmoothYawCorrection(chuanStartYaw));
        } else {
          cmdBrake();
          comp_reset();
        }
      }
      break;
    }

    default:
      cmdBrake();
      comp_reset();
      break;
  }
}

void runProgram_DanhNhanhThangNhanh() { runProgram_ChuongTrinhChuan(); }
void runProgram_KhoiDongLai()          { runProgram_ChuongTrinhChuan(); }
void runProgram_ChonDiemDen()          { runProgram_ChuongTrinhChuan(); }
void runProgram_Test1()                { runProgram_ChuongTrinhChuan(); }

static int test2Step = 1;
static int test2SubPhase = 0;
static float startStepYaw = 0.0f;
static unsigned long stepTimerMs = 0;
static unsigned long subActionTimerMs = 0;

void runProgram_Test2() {
  if (!comp_isActive()) {
    test2Step = 1;
    test2SubPhase = 0;
    startStepYaw = sensor.yaw;
    return;
  }

  switch (test2Step) {
    case 1: {
      int spd = test2Steps[0].speed;
      unsigned long durationMs = (unsigned long)(test2Steps[0].timeSec * 1000.0f);

      if (test2SubPhase == 0) {
        stepTimerMs = millis();
        startStepYaw = sensor.yaw;
        test2SubPhase = 1;
      }
      else if (test2SubPhase == 1) { 
        if (millis() - stepTimerMs < durationMs) {
          cmdMove(0, spd, getSmoothYawCorrection(startStepYaw));
        } else {
          cmdBrake();
          subActionTimerMs = millis();
          test2SubPhase = 2; // Static brake 400ms
        }
      }
      else if (test2SubPhase == 2) { 
        cmdBrake();
        if (millis() - subActionTimerMs >= 400) {
          startStepYaw += 90.0f; // Turn Right 90 deg
          test2SubPhase = 3;
        }
      }
      else if (test2SubPhase == 3) { 
        float err = startStepYaw - sensor.yaw;
        while (err > 180.0f)  err -= 360.0f;
        while (err < -180.0f) err += 360.0f;

        if (fabs(err) > 2.5f) {
          cmdMove(0, 0, getSmoothYawCorrection(startStepYaw, true));
        } else {
          cmdBrake();
          test2Step = 2;
          test2SubPhase = 0;
        }
      }
      break;
    }

    default:
      cmdBrake();
      comp_reset();
      break;
  }
}

void runProgram_Test3() { runProgram_Test2(); }
void runProgram_CircleConstantHeading() {}

void runProgram_TestMotor() {
  if (!comp_isActive()) {
    testMotorPhase = 0;
    testMotorTimerMs = 0;
    testMotorActiveWheel = 0;
    return;
  }

  int spd = params.baseSpeed;
  if (spd < 35) spd = 35; // Minimum PWM to overcome friction

  unsigned long now = millis();

  switch (testMotorPhase) {
    case 0:
      testMotorTimerMs = now;
      testMotorPhase = 1;
      break;

    // WHEEL 1: FL (Front-Left)
    case 1:
      testMotorActiveWheel = 1;
      if (now - testMotorTimerMs < 2500) {
        sendToMega("$PWM," + String(spd) + ",0,0,0");
      } else {
        cmdBrake();
        testMotorTimerMs = now;
        testMotorPhase = 2;
      }
      break;

    case 2: // Pause 500ms
      testMotorActiveWheel = 0;
      cmdBrake();
      if (now - testMotorTimerMs >= 500) {
        testMotorTimerMs = now;
        testMotorPhase = 3;
      }
      break;

    // WHEEL 2: FR (Front-Right)
    case 3:
      testMotorActiveWheel = 2;
      if (now - testMotorTimerMs < 2500) {
        sendToMega("$PWM,0," + String(spd) + ",0,0");
      } else {
        cmdBrake();
        testMotorTimerMs = now;
        testMotorPhase = 4;
      }
      break;

    case 4: // Pause 500ms
      testMotorActiveWheel = 0;
      cmdBrake();
      if (now - testMotorTimerMs >= 500) {
        testMotorTimerMs = now;
        testMotorPhase = 5;
      }
      break;

    // WHEEL 3: RL (Rear-Left)
    case 5:
      testMotorActiveWheel = 3;
      if (now - testMotorTimerMs < 2500) {
        sendToMega("$PWM,0,0," + String(spd) + ",0");
      } else {
        cmdBrake();
        testMotorTimerMs = now;
        testMotorPhase = 6;
      }
      break;

    case 6: // Pause 500ms
      testMotorActiveWheel = 0;
      cmdBrake();
      if (now - testMotorTimerMs >= 500) {
        testMotorTimerMs = now;
        testMotorPhase = 7;
      }
      break;

    // WHEEL 4: RR (Rear-Right)
    case 7:
      testMotorActiveWheel = 4;
      if (now - testMotorTimerMs < 2500) {
        sendToMega("$PWM,0,0,0," + String(spd));
      } else {
        cmdBrake();
        testMotorTimerMs = now;
        testMotorPhase = 8;
      }
      break;

    case 8: // Finish Motor Test
      cmdBrake();
      testMotorActiveWheel = 0;
      comp_reset();
      testMotorPhase = 0;
      break;

    default:
      cmdBrake();
      testMotorActiveWheel = 0;
      comp_reset();
      testMotorPhase = 0;
      break;
  }
}

void runProgram_TestRulo()  { setRuloSpeed(ruloTestSpeed); }
void runProgram_TestRelay() {}
void runProgram_TestServo() {}

void executeAutonTask() {
  switch (primedTarget) {
    case 0:  runProgram_ChuongTrinhChuan();       break; 
    case 1:  runProgram_DanhNhanhThangNhanh();  break; 
    case 2:  runProgram_KhoiDongLai();          break; 
    case 3:  runProgram_ChonDiemDen();          break; 
    case 4:  runProgram_Test1();                break; 
    case 5:  runProgram_Test2();                break; 
    case 6:  runProgram_Test3();                break; 
    case 7:  runProgram_CircleConstantHeading();break; 
    case 8: 
      cmdMove(0, 0, 0);
      if (auton_processDispenseBall(3)) {
        cmdBrake();
        comp_reset();
      }
      break; 

    case 9: 
      cmdMove(0, 0, 0);
      if (auton_processReceiveBall()) {
        cmdBrake();
        comp_reset();
      }
      break;  
    case 10: runProgram_TestMotor();            break; 
    case 11: runProgram_TestRulo();             break; 
    case 12: runProgram_TestRelay();            break; 
    case 13: runProgram_TestServo();            break; 

    default:
      cmdBrake();
      comp_reset();
      break;
  }
}