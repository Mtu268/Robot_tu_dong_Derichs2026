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
    if (mag < 32) mag = 32; // Strong minimum turning power for final rotation
    int sign = (targetW >= 0) ? 1 : -1;
    return constrain(sign * mag, -100, 100);
  }

  return constrain((int)targetW, -85, 85);
}

// Distance holding while strafing/moving: target 30mm with +-10mm deadband
static int getDispenseHoldSpeed(uint16_t currentDist, uint16_t targetDist = 30) {
  int err = (int)currentDist - (int)targetDist;
  if (abs(err) <= 10) return 0; // Deadband window: 20mm to 40mm -> 0 speed
  
  int sign = (err > 0) ? 1 : -1;
  int effectiveErr = abs(err) - 10;
  int spd = 22 + (int)(effectiveErr * 1.0f);
  return sign * constrain(spd, 22, 38);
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

  subStep = chuanStep;

  switch (chuanStep) {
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
          chuanStartYaw += 90.0f;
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

    // Step 4: Diagonal approach to corner
    case 4: {
      int spd = chuanSteps[3].speed;

      int vx = -spd;
      int vy = spd;

      uint16_t distLeft  = sensor.dist[2];
      uint16_t distFront = sensor.dist[0];

      if (distLeft <= 100)  vx = -max(spd / 2, 28);
      if (distFront <= 100) vy = max(spd / 2, 28);

      if (distLeft <= 10)  vx = 0;
      if (distFront <= 10) vy = 0;

      if (distLeft <= 10 && distFront <= 10) {
        cmdBrake();
        chuanStep = 5;
        chuanSubPhase = 0;
      } else {
        cmdMove(vx, vy, getSmoothYawCorrection(chuanStartYaw));
      }
      break;
    }

    // Step 5: Dispense ball (Center line -> Touch <10mm -> Back off >20mm -> Dispense 3)
    case 5: {
      int spd = chuanSteps[4].speed;

      if (chuanSubPhase == 0) {
        chuanTimerMs = millis();
        chuanSubPhase = 1;
      }
      else if (chuanSubPhase == 1) {
        int vyHold = getDispenseHoldSpeed(sensor.dist[0], 30);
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

        if ((blackMask & 0x04) != 0) {
          vxAlign = 0;
        } else if (blackMask & 0x18) {
          vxAlign = -28;
        } else if (blackMask & 0x03) {
          vxAlign = 28;
        } else {
          vxAlign = 28;
        }

        if (vxAlign == 0) {
          cmdBrake();
          chuanSubPhase = 3; // Advance to touch wall < 10mm
        } else {
          cmdMove(vxAlign, 0, getSmoothYawCorrection(chuanStartYaw));
        }
      }
      else if (chuanSubPhase == 3) {
        if (sensor.dist[0] > 10) {
          cmdMove(0, 28, getSmoothYawCorrection(chuanStartYaw)); // Touch forward < 10mm
        } else {
          cmdBrake();
          chuanSubPhase = 4; // Touch complete, proceed to back off > 20mm
        }
      }
      else if (chuanSubPhase == 4) {
        if (sensor.dist[0] <= 20) {
          cmdMove(0, -28, getSmoothYawCorrection(chuanStartYaw)); // Back off > 20mm
        } else {
          cmdBrake();
          auton_resetDispenseState();
          chuanSubPhase = 5; // Back off complete, start dispensing
        }
      }
      else if (chuanSubPhase == 5) {
        cmdMove(0, 0, 0); // Lock stationary
        if (auton_processDispenseBall(3)) {
          cmdBrake();
          chuanStep = 6;
          chuanSubPhase = 0;
        }
      }
      break;
    }

    // Step 6: Strafe right -> Detect black line -> Center on line -> Brake -> Proceed to Step 7 (No ball dispensing)
    case 6: {
      int spd = chuanSteps[5].speed;

      if (chuanSubPhase == 0) {
        chuanTimerMs = millis();
        chuanSubPhase = 1;
      }
      else if (chuanSubPhase == 1) {
        int vyHold = getDispenseHoldSpeed(sensor.dist[0], 30);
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
        int vyHold = getDispenseHoldSpeed(sensor.dist[0], 30);

        if ((blackMask & 0x04) != 0) {
          vxAlign = 0;
        } else if (blackMask & 0x18) {
          vxAlign = -28;
        } else if (blackMask & 0x03) {
          vxAlign = 28;
        } else {
          vxAlign = 28; // Creep right
        }

        if (vxAlign == 0) {
          cmdBrake();
          chuanSubActionTimerMs = millis();
          chuanSubPhase = 3;
        } else {
          cmdMove(vxAlign, vyHold, getSmoothYawCorrection(chuanStartYaw));
        }
      }
      else if (chuanSubPhase == 3) {
        cmdBrake();
        if (millis() - chuanSubActionTimerMs >= 300) {
          chuanStep = 7;
          chuanSubPhase = 0;
        }
      }
      break;
    }

    // Step 7: Receive ball area - Reverse to < 10mm from back wall -> Stop stationary -> Receive
    case 7: {
      int spd = chuanSteps[6].speed;

      if (chuanSubPhase == 0) {
        if (sensor.dist[1] > 10) {
          cmdMove(0, -max(spd, 28), getSmoothYawCorrection(chuanStartYaw)); // Reverse to <10mm
        } else {
          cmdBrake();
          auton_resetReceiveState();
          chuanSubPhase = 1;
        }
      }
      else if (chuanSubPhase == 1) {
        cmdMove(0, 0, 0); // Lock brakes completely stationary
        if (auton_processReceiveBall()) {
          cmdBrake();
          chuanStep = 8;
          chuanSubPhase = 0;
        }
      }
      break;
    }

    // Step 8: Dispense ball after receiving (Touch <10mm -> Back off >20mm -> Dispense 3)
    case 8: {
      int spd = chuanSteps[7].speed;

      if (chuanSubPhase == 0) {
        if (sensor.dist[0] > 10) {
          cmdMove(0, max(spd, 28), getSmoothYawCorrection(chuanStartYaw)); // Approach front wall < 10mm
        } else {
          cmdBrake();
          chuanSubPhase = 1;
        }
      }
      else if (chuanSubPhase == 1) {
        if (sensor.dist[0] <= 20) {
          cmdMove(0, -28, getSmoothYawCorrection(chuanStartYaw)); // Back off > 20mm
        } else {
          cmdBrake();
          auton_resetDispenseState();
          chuanSubPhase = 2;
        }
      }
      else if (chuanSubPhase == 2) {
        cmdMove(0, 0, 0); // Lock brakes completely stationary
        if (auton_processDispenseBall(3)) {
          cmdBrake();
          chuanStep = 9;
          chuanSubPhase = 0;
        }
      }
      break;
    }

    // Step 9: Dispense ball (Center line -> Touch <10mm -> Back off >20mm -> Dispense 3)
    case 9: {
      int spd = chuanSteps[8].speed;

      if (chuanSubPhase == 0) {
        chuanTimerMs = millis();
        chuanSubPhase = 1;
      }
      else if (chuanSubPhase == 1) {
        int vyHold = getDispenseHoldSpeed(sensor.dist[0], 30);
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

        if ((blackMask & 0x04) != 0) {
          vxAlign = 0;
        } else if (blackMask & 0x18) {
          vxAlign = -28;
        } else if (blackMask & 0x03) {
          vxAlign = 28;
        } else {
          vxAlign = 28; 
        }

        if (vxAlign == 0) {
          cmdBrake();
          chuanSubPhase = 3;
        } else {
          cmdMove(vxAlign, 0, getSmoothYawCorrection(chuanStartYaw));
        }
      }
      else if (chuanSubPhase == 3) {
        if (sensor.dist[0] > 10) {
          cmdMove(0, 28, getSmoothYawCorrection(chuanStartYaw));
        } else {
          cmdBrake();
          chuanSubPhase = 4;
        }
      }
      else if (chuanSubPhase == 4) {
        if (sensor.dist[0] <= 20) {
          cmdMove(0, -28, getSmoothYawCorrection(chuanStartYaw));
        } else {
          cmdBrake();
          auton_resetDispenseState();
          chuanSubPhase = 5;
        }
      }
      else if (chuanSubPhase == 5) {
        cmdMove(0, 0, 0);
        if (auton_processDispenseBall(3)) {
          cmdBrake();
          chuanStep = 10;
          chuanSubPhase = 0;
        }
      }
      break;
    }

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

    // Step 12: Diagonal backward-right corner approach
    case 12: {
      int spd = chuanSteps[11].speed;

      int vx = spd;
      int vy = -spd;

      uint16_t distRight = sensor.dist[3];
      uint16_t distBack  = sensor.dist[1];

      if (distRight <= 100) vx = max(spd / 2, 28);
      if (distBack <= 100)  vy = -max(spd / 2, 28);

      if (distRight <= 10) vx = 0;
      if (distBack <= 10)  vy = 0;

      if (distRight <= 10 && distBack <= 10) {
        cmdBrake();
        chuanStep = 13;
        chuanSubPhase = 0;
      } else {
        cmdMove(vx, vy, getSmoothYawCorrection(chuanStartYaw));
      }
      break;
    }

    // Step 13: Receive ball area - Center line -> Reverse to < 10mm -> Stop stationary -> Receive
    case 13: {
      int spd = chuanSteps[12].speed;

      if (chuanSubPhase == 0) {
        chuanTimerMs = millis();
        chuanSubPhase = 1;
      }
      else if (chuanSubPhase == 1) {
        cmdMove(-spd, 0, getSmoothYawCorrection(chuanStartYaw));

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
          vxAlign = -28; 
        }

        if (vxAlign == 0) {
          cmdBrake();
          chuanSubPhase = 3; // Line centered, now reverse to < 10mm
        } else {
          cmdMove(vxAlign, 0, getSmoothYawCorrection(chuanStartYaw));
        }
      }
      else if (chuanSubPhase == 3) {
        if (sensor.dist[1] > 10) {
          cmdMove(0, -28, getSmoothYawCorrection(chuanStartYaw)); // Reverse to < 10mm
        } else {
          cmdBrake();
          auton_resetReceiveState();
          chuanSubPhase = 4;
        }
      }
      else if (chuanSubPhase == 4) {
        cmdMove(0, 0, 0); // Lock stationary
        if (auton_processReceiveBall()) {
          cmdBrake();
          chuanStep = 14;
          chuanSubPhase = 0;
        }
      }
      break;
    }

    // Step 14: Drive straight forward -> Touch < 10mm -> Back off > 20mm -> Proceed
    case 14: {
      int spd = chuanSteps[13].speed;

      if (chuanSubPhase == 0) {
        if (sensor.dist[0] > 10) {
          cmdMove(0, max(spd, 28), getSmoothYawCorrection(chuanStartYaw));
        } else {
          cmdBrake();
          chuanSubPhase = 1;
        }
      }
      else if (chuanSubPhase == 1) {
        if (sensor.dist[0] <= 20) {
          cmdMove(0, -28, getSmoothYawCorrection(chuanStartYaw));
        } else {
          cmdBrake();
          chuanStep = 15;
          chuanSubPhase = 0;
        }
      }
      break;
    }

    // Step 15: Dispense ball (Center line -> Touch <10mm -> Back off >20mm -> Dispense 1)
    case 15: {
      int spd = chuanSteps[14].speed;

      if (chuanSubPhase == 0) {
        chuanTimerMs = millis();
        chuanSubPhase = 1;
      }
      else if (chuanSubPhase == 1) {
        int vyHold = getDispenseHoldSpeed(sensor.dist[0], 30);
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

        if ((blackMask & 0x04) != 0) {
          vxAlign = 0;
        } else if (blackMask & 0x18) {
          vxAlign = -28;
        } else if (blackMask & 0x03) {
          vxAlign = 28;
        } else {
          vxAlign = -28; 
        }

        if (vxAlign == 0) {
          cmdBrake();
          chuanSubPhase = 3;
        } else {
          cmdMove(vxAlign, 0, getSmoothYawCorrection(chuanStartYaw));
        }
      }
      else if (chuanSubPhase == 3) {
        if (sensor.dist[0] > 10) {
          cmdMove(0, 28, getSmoothYawCorrection(chuanStartYaw));
        } else {
          cmdBrake();
          chuanSubPhase = 4;
        }
      }
      else if (chuanSubPhase == 4) {
        if (sensor.dist[0] <= 20) {
          cmdMove(0, -28, getSmoothYawCorrection(chuanStartYaw));
        } else {
          cmdBrake();
          auton_resetDispenseState();
          chuanSubPhase = 5;
        }
      }
      else if (chuanSubPhase == 5) {
        cmdMove(0, 0, 0);
        if (auton_processDispenseBall(1)) {
          cmdBrake();
          chuanStep = 16;
          chuanSubPhase = 0;
        }
      }
      break;
    }

    // Step 16: Dispense ball (Center line -> Touch <10mm -> Back off >20mm -> Dispense 1)
    case 16: {
      int spd = chuanSteps[15].speed;

      if (chuanSubPhase == 0) {
        chuanTimerMs = millis();
        chuanSubPhase = 1;
      }
      else if (chuanSubPhase == 1) {
        int vyHold = getDispenseHoldSpeed(sensor.dist[0], 30);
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

        if ((blackMask & 0x04) != 0) {
          vxAlign = 0;
        } else if (blackMask & 0x18) {
          vxAlign = -28;
        } else if (blackMask & 0x03) {
          vxAlign = 28;
        } else {
          vxAlign = 28; 
        }

        if (vxAlign == 0) {
          cmdBrake();
          chuanSubPhase = 3;
        } else {
          cmdMove(vxAlign, 0, getSmoothYawCorrection(chuanStartYaw));
        }
      }
      else if (chuanSubPhase == 3) {
        if (sensor.dist[0] > 10) {
          cmdMove(0, 28, getSmoothYawCorrection(chuanStartYaw));
        } else {
          cmdBrake();
          chuanSubPhase = 4;
        }
      }
      else if (chuanSubPhase == 4) {
        if (sensor.dist[0] <= 20) {
          cmdMove(0, -28, getSmoothYawCorrection(chuanStartYaw));
        } else {
          cmdBrake();
          auton_resetDispenseState();
          chuanSubPhase = 5;
        }
      }
      else if (chuanSubPhase == 5) {
        cmdMove(0, 0, 0);
        if (auton_processDispenseBall(1)) {
          cmdBrake();
          chuanStep = 17;
          chuanSubPhase = 0;
        }
      }
      break;
    }

    // Step 17: Dispense ball (Center line -> Touch <10mm -> Back off >20mm -> Dispense 1)
    case 17: {
      int spd = chuanSteps[16].speed;

      if (chuanSubPhase == 0) {
        chuanTimerMs = millis();
        chuanSubPhase = 1;
      }
      else if (chuanSubPhase == 1) {
        int vyHold = getDispenseHoldSpeed(sensor.dist[0], 30);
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

        if ((blackMask & 0x04) != 0) {
          vxAlign = 0;
        } else if (blackMask & 0x18) {
          vxAlign = -28;
        } else if (blackMask & 0x03) {
          vxAlign = 28;
        } else {
          vxAlign = 28; 
        }

        if (vxAlign == 0) {
          cmdBrake();
          chuanSubPhase = 3;
        } else {
          cmdMove(vxAlign, 0, getSmoothYawCorrection(chuanStartYaw));
        }
      }
      else if (chuanSubPhase == 3) {
        if (sensor.dist[0] > 10) {
          cmdMove(0, 28, getSmoothYawCorrection(chuanStartYaw));
        } else {
          cmdBrake();
          chuanSubPhase = 4;
        }
      }
      else if (chuanSubPhase == 4) {
        if (sensor.dist[0] <= 20) {
          cmdMove(0, -28, getSmoothYawCorrection(chuanStartYaw));
        } else {
          cmdBrake();
          auton_resetDispenseState();
          chuanSubPhase = 5;
        }
      }
      else if (chuanSubPhase == 5) {
        cmdMove(0, 0, 0);
        if (auton_processDispenseBall(1)) {
          cmdBrake();
          chuanStep = 18;
          chuanSubPhase = 0;
        }
      }
      break;
    }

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

static int danhNhanhStep = 1;
static int danhNhanhSubPhase = 0;
static float danhNhanhStartYaw = 0.0f;
static unsigned long danhNhanhTimerMs = 0;
static unsigned long danhNhanhSubActionTimerMs = 0;

void runProgram_DanhNhanhThangNhanh() {
  if (!comp_isActive()) {
    danhNhanhStep = 1;
    danhNhanhSubPhase = 0;
    subStep = 1;
    danhNhanhStartYaw = sensor.yaw;
    return;
  }

  subStep = danhNhanhStep;

  switch (danhNhanhStep) {
    case 1: {
      int spd = danhNhanhSteps[0].speed;
      unsigned long durationMs = (unsigned long)(danhNhanhSteps[0].timeSec * 1000.0f);

      if (danhNhanhSubPhase == 0) {
        danhNhanhTimerMs = millis();
        danhNhanhStartYaw = sensor.yaw;
        danhNhanhSubPhase = 1;
      }
      else if (danhNhanhSubPhase == 1) {
        if (millis() - danhNhanhTimerMs < durationMs) {
          cmdMove(0, spd, getSmoothYawCorrection(danhNhanhStartYaw));
        } else {
          cmdBrake();
          danhNhanhSubActionTimerMs = millis();
          danhNhanhSubPhase = 2;
        }
      }
      else if (danhNhanhSubPhase == 2) {
        cmdBrake();
        if (millis() - danhNhanhSubActionTimerMs >= 400) {
          danhNhanhStartYaw += 90.0f;
          danhNhanhSubPhase = 3;
        }
      }
      else if (danhNhanhSubPhase == 3) {
        float err = danhNhanhStartYaw - sensor.yaw;
        while (err > 180.0f)  err -= 360.0f;
        while (err < -180.0f) err += 360.0f;

        if (fabs(err) > 2.5f) {
          cmdMove(0, 0, getSmoothYawCorrection(danhNhanhStartYaw, true));
        } else {
          cmdBrake();
          danhNhanhStep = 2;
          danhNhanhSubPhase = 0;
        }
      }
      break;
    }

    case 2: {
      int spd = danhNhanhSteps[1].speed;
      unsigned long durationMs = (unsigned long)(danhNhanhSteps[1].timeSec * 1000.0f);

      if (danhNhanhSubPhase == 0) {
        danhNhanhTimerMs = millis();
        danhNhanhSubPhase = 1;
      }
      else if (danhNhanhSubPhase == 1) {
        if (millis() - danhNhanhTimerMs < durationMs) {
          cmdMove(0, spd, getSmoothYawCorrection(danhNhanhStartYaw));
        } else {
          cmdBrake();
          danhNhanhSubActionTimerMs = millis();
          danhNhanhSubPhase = 2;
        }
      }
      else if (danhNhanhSubPhase == 2) {
        cmdBrake();
        if (millis() - danhNhanhSubActionTimerMs >= 400) {
          danhNhanhStep = 3;
          danhNhanhSubPhase = 0;
        }
      }
      break;
    }

    case 3: {
      int spd = danhNhanhSteps[2].speed;
      unsigned long durationMs = (unsigned long)(danhNhanhSteps[2].timeSec * 1000.0f);

      if (danhNhanhSubPhase == 0) {
        danhNhanhTimerMs = millis();
        danhNhanhSubPhase = 1;
      }
      else if (danhNhanhSubPhase == 1) {
        if (millis() - danhNhanhTimerMs < durationMs) {
          cmdMove(-spd, 0, getSmoothYawCorrection(danhNhanhStartYaw));
        } else {
          cmdBrake();
          danhNhanhSubActionTimerMs = millis();
          danhNhanhSubPhase = 2;
        }
      }
      else if (danhNhanhSubPhase == 2) {
        cmdBrake();
        if (millis() - danhNhanhSubActionTimerMs >= 400) {
          danhNhanhStep = 4;
          danhNhanhSubPhase = 0;
        }
      }
      break;
    }

    case 4: {
      int spd = danhNhanhSteps[3].speed;

      int vx = -spd;
      int vy = spd;

      uint16_t distLeft  = sensor.dist[2];
      uint16_t distFront = sensor.dist[0];

      if (distLeft <= 100)  vx = -max(spd / 2, 28);
      if (distFront <= 100) vy = max(spd / 2, 28);

      if (distLeft <= 10)  vx = 0;
      if (distFront <= 10) vy = 0;

      if (distLeft <= 10 && distFront <= 10) {
        cmdBrake();
        danhNhanhStep = 5;
        danhNhanhSubPhase = 0;
      } else {
        cmdMove(vx, vy, getSmoothYawCorrection(danhNhanhStartYaw));
      }
      break;
    }

    case 5: {
      int spd = danhNhanhSteps[4].speed;

      if (danhNhanhSubPhase == 0) {
        danhNhanhTimerMs = millis();
        danhNhanhSubPhase = 1;
      }
      else if (danhNhanhSubPhase == 1) {
        int vyHold = getDispenseHoldSpeed(sensor.dist[0], 30);
        cmdMove(spd, vyHold, getSmoothYawCorrection(danhNhanhStartYaw));

        uint8_t blackMask = (~sensor.line[0]) & 0x1F;
        if ((millis() - danhNhanhTimerMs >= 1000) && (blackMask != 0)) {
          danhNhanhSubPhase = 2;
        }
      }
      else if (danhNhanhSubPhase == 2) {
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
          vxAlign = 28;
        }

        if (vxAlign == 0) {
          cmdBrake();
          danhNhanhSubPhase = 3;
        } else {
          cmdMove(vxAlign, 0, getSmoothYawCorrection(danhNhanhStartYaw));
        }
      }
      else if (danhNhanhSubPhase == 3) {
        if (sensor.dist[0] > 10) {
          cmdMove(0, 28, getSmoothYawCorrection(danhNhanhStartYaw));
        } else {
          cmdBrake();
          danhNhanhSubPhase = 4;
        }
      }
      else if (danhNhanhSubPhase == 4) {
        if (sensor.dist[0] <= 20) {
          cmdMove(0, -28, getSmoothYawCorrection(danhNhanhStartYaw));
        } else {
          cmdBrake();
          auton_resetDispenseState();
          danhNhanhSubPhase = 5;
        }
      }
      else if (danhNhanhSubPhase == 5) {
        cmdMove(0, 0, 0);
        if (auton_processDispenseBall(1)) {
          cmdBrake();
          danhNhanhStep = 6;
          danhNhanhSubPhase = 0;
        }
      }
      break;
    }

    case 6: {
      int spd = danhNhanhSteps[5].speed;

      if (danhNhanhSubPhase == 0) {
        danhNhanhTimerMs = millis();
        danhNhanhSubPhase = 1;
      }
      else if (danhNhanhSubPhase == 1) {
        int vyHold = getDispenseHoldSpeed(sensor.dist[0], 30);
        cmdMove(spd, vyHold, getSmoothYawCorrection(danhNhanhStartYaw));

        uint8_t blackMask = (~sensor.line[0]) & 0x1F;
        if ((millis() - danhNhanhTimerMs >= 1000) && (blackMask != 0)) {
          danhNhanhSubPhase = 2;
        }
      }
      else if (danhNhanhSubPhase == 2) {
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
          vxAlign = 28;
        }

        if (vxAlign == 0) {
          cmdBrake();
          danhNhanhSubPhase = 3;
        } else {
          cmdMove(vxAlign, 0, getSmoothYawCorrection(danhNhanhStartYaw));
        }
      }
      else if (danhNhanhSubPhase == 3) {
        if (sensor.dist[0] > 10) {
          cmdMove(0, 28, getSmoothYawCorrection(danhNhanhStartYaw));
        } else {
          cmdBrake();
          danhNhanhSubPhase = 4;
        }
      }
      else if (danhNhanhSubPhase == 4) {
        if (sensor.dist[0] <= 20) {
          cmdMove(0, -28, getSmoothYawCorrection(danhNhanhStartYaw));
        } else {
          cmdBrake();
          auton_resetDispenseState();
          danhNhanhSubPhase = 5;
        }
      }
      else if (danhNhanhSubPhase == 5) {
        cmdMove(0, 0, 0);
        if (auton_processDispenseBall(1)) {
          cmdBrake();
          danhNhanhStep = 7;
          danhNhanhSubPhase = 0;
        }
      }
      break;
    }

    case 7: {
      int spd = danhNhanhSteps[6].speed;

      if (danhNhanhSubPhase == 0) {
        danhNhanhTimerMs = millis();
        danhNhanhSubPhase = 1;
      }
      else if (danhNhanhSubPhase == 1) {
        int vyHold = getDispenseHoldSpeed(sensor.dist[0], 30);
        cmdMove(spd, vyHold, getSmoothYawCorrection(danhNhanhStartYaw));

        uint8_t blackMask = (~sensor.line[0]) & 0x1F;
        if ((millis() - danhNhanhTimerMs >= 1000) && (blackMask != 0)) {
          danhNhanhSubPhase = 2;
        }
      }
      else if (danhNhanhSubPhase == 2) {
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
          vxAlign = 28;
        }

        if (vxAlign == 0) {
          cmdBrake();
          danhNhanhSubPhase = 3;
        } else {
          cmdMove(vxAlign, 0, getSmoothYawCorrection(danhNhanhStartYaw));
        }
      }
      else if (danhNhanhSubPhase == 3) {
        if (sensor.dist[0] > 10) {
          cmdMove(0, 28, getSmoothYawCorrection(danhNhanhStartYaw));
        } else {
          cmdBrake();
          danhNhanhSubPhase = 4;
        }
      }
      else if (danhNhanhSubPhase == 4) {
        if (sensor.dist[0] <= 20) {
          cmdMove(0, -28, getSmoothYawCorrection(danhNhanhStartYaw));
        } else {
          cmdBrake();
          auton_resetDispenseState();
          danhNhanhSubPhase = 5;
        }
      }
      else if (danhNhanhSubPhase == 5) {
        cmdMove(0, 0, 0);
        if (auton_processDispenseBall(1)) {
          cmdBrake();
          danhNhanhStep = 8;
          danhNhanhSubPhase = 0;
        }
      }
      break;
    }

    case 8: {
      int spd = danhNhanhSteps[7].speed;
      unsigned long durationMs = (unsigned long)(danhNhanhSteps[7].timeSec * 1000.0f);

      if (danhNhanhSubPhase == 0) {
        danhNhanhTimerMs = millis();
        danhNhanhSubPhase = 1;
      }
      else if (danhNhanhSubPhase == 1) {
        if (millis() - danhNhanhTimerMs < durationMs) {
          cmdMove(0, -spd, getSmoothYawCorrection(danhNhanhStartYaw));
        } else {
          cmdBrake();
          danhNhanhStep = 9;
          danhNhanhSubPhase = 0;
        }
      }
      break;
    }

    case 9: {
      int spd = danhNhanhSteps[8].speed;
      unsigned long durationMs = (unsigned long)(danhNhanhSteps[8].timeSec * 1000.0f);

      if (danhNhanhSubPhase == 0) {
        danhNhanhTimerMs = millis();
        danhNhanhSubPhase = 1;
      }
      else if (danhNhanhSubPhase == 1) {
        if (millis() - danhNhanhTimerMs < durationMs) {
          cmdMove(spd, 0, getSmoothYawCorrection(danhNhanhStartYaw));
        } else {
          cmdBrake();
          danhNhanhStep = 10;
          danhNhanhSubPhase = 0;
        }
      }
      break;
    }

    case 10: {
      int spd = danhNhanhSteps[9].speed;

      int vx = spd;
      int vy = -spd;

      uint16_t distRight = sensor.dist[3];
      uint16_t distBack  = sensor.dist[1];

      if (distRight <= 100) vx = max(spd / 2, 28);
      if (distBack <= 100)  vy = -max(spd / 2, 28);

      if (distRight <= 10) vx = 0;
      if (distBack <= 10)  vy = 0;

      if (distRight <= 10 && distBack <= 10) {
        cmdBrake();
        danhNhanhStep = 11;
        danhNhanhSubPhase = 0;
      } else {
        cmdMove(vx, vy, getSmoothYawCorrection(danhNhanhStartYaw));
      }
      break;
    }

    // STEP 11: Receive ball area - Center line -> Reverse < 10mm -> Receive
    case 11: {
      int spd = danhNhanhSteps[10].speed;

      if (danhNhanhSubPhase == 0) {
        danhNhanhTimerMs = millis();
        danhNhanhSubPhase = 1;
      }
      else if (danhNhanhSubPhase == 1) {
        cmdMove(-spd, 0, getSmoothYawCorrection(danhNhanhStartYaw));

        uint8_t blackMask = (~sensor.line[0]) & 0x1F;
        if ((millis() - danhNhanhTimerMs >= 1000) && (blackMask != 0)) {
          danhNhanhSubPhase = 2;
        }
      }
      else if (danhNhanhSubPhase == 2) {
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
          vxAlign = -28; 
        }

        if (vxAlign == 0) {
          cmdBrake();
          danhNhanhSubPhase = 3;
        } else {
          cmdMove(vxAlign, 0, getSmoothYawCorrection(danhNhanhStartYaw));
        }
      }
      else if (danhNhanhSubPhase == 3) {
        if (sensor.dist[1] > 10) {
          cmdMove(0, -28, getSmoothYawCorrection(danhNhanhStartYaw));
        } else {
          cmdBrake();
          auton_resetReceiveState();
          danhNhanhSubPhase = 4;
        }
      }
      else if (danhNhanhSubPhase == 4) {
        cmdMove(0, 0, 0); // Lock stationary
        if (auton_processReceiveBall()) {
          cmdBrake();
          danhNhanhStep = 12;
          danhNhanhSubPhase = 0;
        }
      }
      break;
    }

    case 12: {
      int spd = danhNhanhSteps[11].speed;

      if (danhNhanhSubPhase == 0) {
        if (sensor.dist[0] > 10) {
          cmdMove(0, max(spd, 28), getSmoothYawCorrection(danhNhanhStartYaw));
        } else {
          cmdBrake();
          danhNhanhSubPhase = 1;
        }
      }
      else if (danhNhanhSubPhase == 1) {
        if (sensor.dist[0] <= 20) {
          cmdMove(0, -28, getSmoothYawCorrection(danhNhanhStartYaw));
        } else {
          cmdBrake();
          danhNhanhStep = 13;
          danhNhanhSubPhase = 0;
        }
      }
      break;
    }

    case 13: {
      int spd = danhNhanhSteps[12].speed;

      if (danhNhanhSubPhase == 0) {
        danhNhanhTimerMs = millis();
        danhNhanhSubPhase = 1;
      }
      else if (danhNhanhSubPhase == 1) {
        int vyHold = getDispenseHoldSpeed(sensor.dist[0], 30);
        cmdMove(-spd, vyHold, getSmoothYawCorrection(danhNhanhStartYaw));

        uint8_t blackMask = (~sensor.line[0]) & 0x1F;
        if ((millis() - danhNhanhTimerMs >= 1000) && (blackMask != 0)) {
          danhNhanhSubPhase = 2;
        }
      }
      else if (danhNhanhSubPhase == 2) {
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
          vxAlign = -28;
        }

        if (vxAlign == 0) {
          cmdBrake();
          danhNhanhSubPhase = 3;
        } else {
          cmdMove(vxAlign, 0, getSmoothYawCorrection(danhNhanhStartYaw));
        }
      }
      else if (danhNhanhSubPhase == 3) {
        if (sensor.dist[0] > 10) {
          cmdMove(0, 28, getSmoothYawCorrection(danhNhanhStartYaw));
        } else {
          cmdBrake();
          danhNhanhSubPhase = 4;
        }
      }
      else if (danhNhanhSubPhase == 4) {
        if (sensor.dist[0] <= 20) {
          cmdMove(0, -28, getSmoothYawCorrection(danhNhanhStartYaw));
        } else {
          cmdBrake();
          auton_resetDispenseState();
          danhNhanhSubPhase = 5;
        }
      }
      else if (danhNhanhSubPhase == 5) {
        cmdMove(0, 0, 0);
        if (auton_processDispenseBall(1)) {
          cmdBrake();
          danhNhanhStep = 14;
          danhNhanhSubPhase = 0;
        }
      }
      break;
    }

    case 14: {
      int spd = danhNhanhSteps[13].speed;

      if (danhNhanhSubPhase == 0) {
        danhNhanhTimerMs = millis();
        danhNhanhSubPhase = 1;
      }
      else if (danhNhanhSubPhase == 1) {
        int vyHold = getDispenseHoldSpeed(sensor.dist[0], 30);
        cmdMove(spd, vyHold, getSmoothYawCorrection(danhNhanhStartYaw));

        uint8_t blackMask = (~sensor.line[0]) & 0x1F;
        if ((millis() - danhNhanhTimerMs >= 1000) && (blackMask != 0)) {
          danhNhanhSubPhase = 2;
        }
      }
      else if (danhNhanhSubPhase == 2) {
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
          vxAlign = 28;
        }

        if (vxAlign == 0) {
          cmdBrake();
          danhNhanhSubPhase = 3;
        } else {
          cmdMove(vxAlign, 0, getSmoothYawCorrection(danhNhanhStartYaw));
        }
      }
      else if (danhNhanhSubPhase == 3) {
        if (sensor.dist[0] > 10) {
          cmdMove(0, 28, getSmoothYawCorrection(danhNhanhStartYaw));
        } else {
          cmdBrake();
          danhNhanhSubPhase = 4;
        }
      }
      else if (danhNhanhSubPhase == 4) {
        if (sensor.dist[0] <= 20) {
          cmdMove(0, -28, getSmoothYawCorrection(danhNhanhStartYaw));
        } else {
          cmdBrake();
          auton_resetDispenseState();
          danhNhanhSubPhase = 5;
        }
      }
      else if (danhNhanhSubPhase == 5) {
        cmdMove(0, 0, 0);
        if (auton_processDispenseBall(1)) {
          cmdBrake();
          danhNhanhStep = 15;
          danhNhanhSubPhase = 0;
        }
      }
      break;
    }

    case 15: {
      int spd = danhNhanhSteps[14].speed;

      if (danhNhanhSubPhase == 0) {
        danhNhanhTimerMs = millis();
        danhNhanhSubPhase = 1;
      }
      else if (danhNhanhSubPhase == 1) {
        int vyHold = getDispenseHoldSpeed(sensor.dist[0], 30);
        cmdMove(spd, vyHold, getSmoothYawCorrection(danhNhanhStartYaw));

        uint8_t blackMask = (~sensor.line[0]) & 0x1F;
        if ((millis() - danhNhanhTimerMs >= 1000) && (blackMask != 0)) {
          danhNhanhSubPhase = 2;
        }
      }
      else if (danhNhanhSubPhase == 2) {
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
          vxAlign = 28;
        }

        if (vxAlign == 0) {
          cmdBrake();
          danhNhanhSubPhase = 3;
        } else {
          cmdMove(vxAlign, 0, getSmoothYawCorrection(danhNhanhStartYaw));
        }
      }
      else if (danhNhanhSubPhase == 3) {
        if (sensor.dist[0] > 10) {
          cmdMove(0, 28, getSmoothYawCorrection(danhNhanhStartYaw));
        } else {
          cmdBrake();
          danhNhanhSubPhase = 4;
        }
      }
      else if (danhNhanhSubPhase == 4) {
        if (sensor.dist[0] <= 20) {
          cmdMove(0, -28, getSmoothYawCorrection(danhNhanhStartYaw));
        } else {
          cmdBrake();
          auton_resetDispenseState();
          danhNhanhSubPhase = 5;
        }
      }
      else if (danhNhanhSubPhase == 5) {
        cmdMove(0, 0, 0);
        if (auton_processDispenseBall(1)) {
          cmdBrake();
          danhNhanhStep = 16;
          danhNhanhSubPhase = 0;
        }
      }
      break;
    }

    case 16: {
      int spd = danhNhanhSteps[15].speed;
      unsigned long durationMs = (unsigned long)(danhNhanhSteps[15].timeSec * 1000.0f);

      if (danhNhanhSubPhase == 0) {
        danhNhanhTimerMs = millis();
        danhNhanhSubPhase = 1;
      }
      else if (danhNhanhSubPhase == 1) {
        if (millis() - danhNhanhTimerMs < durationMs) {
          cmdMove(0, -spd, getSmoothYawCorrection(danhNhanhStartYaw));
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

static int khoiDongStep = 1;
static int khoiDongSubPhase = 0;
static float khoiDongStartYaw = 0.0f;
static unsigned long khoiDongTimerMs = 0;
static unsigned long khoiDongSubActionTimerMs = 0;

void runProgram_KhoiDongLai() {
  if (!comp_isActive()) {
    khoiDongStep = 1;
    khoiDongSubPhase = 0;
    subStep = 1;
    khoiDongStartYaw = sensor.yaw;
    return;
  }

  subStep = khoiDongStep;

  switch (khoiDongStep) {
    case 1: {
      int spd = khoiDongSteps[0].speed;
      unsigned long durationMs = (unsigned long)(khoiDongSteps[0].timeSec * 1000.0f);

      if (khoiDongSubPhase == 0) {
        khoiDongTimerMs = millis();
        khoiDongStartYaw = sensor.yaw;
        khoiDongSubPhase = 1;
      }
      else if (khoiDongSubPhase == 1) {
        if (millis() - khoiDongTimerMs < durationMs) {
          cmdMove(0, spd, getSmoothYawCorrection(khoiDongStartYaw));
        } else {
          cmdBrake();
          khoiDongSubActionTimerMs = millis();
          khoiDongSubPhase = 2;
        }
      }
      else if (khoiDongSubPhase == 2) {
        cmdBrake();
        if (millis() - khoiDongSubActionTimerMs >= 400) {
          khoiDongStartYaw += 90.0f;
          khoiDongSubPhase = 3;
        }
      }
      else if (khoiDongSubPhase == 3) {
        float err = khoiDongStartYaw - sensor.yaw;
        while (err > 180.0f)  err -= 360.0f;
        while (err < -180.0f) err += 360.0f;

        if (fabs(err) > 2.5f) {
          cmdMove(0, 0, getSmoothYawCorrection(khoiDongStartYaw, true));
        } else {
          cmdBrake();
          khoiDongStep = 2;
          khoiDongSubPhase = 0;
        }
      }
      break;
    }

    case 2: {
      int spd = khoiDongSteps[1].speed;
      unsigned long durationMs = (unsigned long)(khoiDongSteps[1].timeSec * 1000.0f);

      if (khoiDongSubPhase == 0) {
        khoiDongTimerMs = millis();
        khoiDongSubPhase = 1;
      }
      else if (khoiDongSubPhase == 1) {
        if (millis() - khoiDongTimerMs < durationMs) {
          cmdMove(0, spd, getSmoothYawCorrection(khoiDongStartYaw));
        } else {
          cmdBrake();
          khoiDongSubActionTimerMs = millis();
          khoiDongSubPhase = 2;
        }
      }
      else if (khoiDongSubPhase == 2) {
        cmdBrake();
        if (millis() - khoiDongSubActionTimerMs >= 400) {
          khoiDongStep = 3;
          khoiDongSubPhase = 0;
        }
      }
      break;
    }

    case 3: {
      int spd = khoiDongSteps[2].speed;
      unsigned long durationMs = (unsigned long)(khoiDongSteps[2].timeSec * 1000.0f);

      if (khoiDongSubPhase == 0) {
        khoiDongTimerMs = millis();
        khoiDongSubPhase = 1;
      }
      else if (khoiDongSubPhase == 1) {
        if (millis() - khoiDongTimerMs < durationMs) {
          cmdMove(spd, 0, getSmoothYawCorrection(khoiDongStartYaw));
        } else {
          cmdBrake();
          khoiDongStep = 4;
          khoiDongSubPhase = 0;
        }
      }
      break;
    }

    case 4: {
      int spd = khoiDongSteps[3].speed;

      int vx = spd;
      int vy = -spd;

      uint16_t distRight = sensor.dist[3];
      uint16_t distBack  = sensor.dist[1];

      if (distRight <= 100) vx = max(spd / 2, 28);
      if (distBack <= 100)  vy = -max(spd / 2, 28);

      if (distRight <= 10) vx = 0;
      if (distBack <= 10)  vy = 0;

      if (distRight <= 10 && distBack <= 10) {
        cmdBrake();
        khoiDongStep = 5;
        khoiDongSubPhase = 0;
      } else {
        cmdMove(vx, vy, getSmoothYawCorrection(khoiDongStartYaw));
      }
      break;
    }

    // Step 5: Receive ball area - Center line -> Reverse < 10mm -> Receive
    case 5: {
      int spd = khoiDongSteps[4].speed;

      if (khoiDongSubPhase == 0) {
        khoiDongTimerMs = millis();
        khoiDongSubPhase = 1;
      }
      else if (khoiDongSubPhase == 1) {
        cmdMove(-spd, 0, getSmoothYawCorrection(khoiDongStartYaw));

        uint8_t blackMask = (~sensor.line[0]) & 0x1F;
        if ((millis() - khoiDongTimerMs >= 1000) && (blackMask != 0)) {
          khoiDongSubPhase = 2;
        }
      }
      else if (khoiDongSubPhase == 2) {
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
          vxAlign = -28; 
        }

        if (vxAlign == 0) {
          cmdBrake();
          khoiDongSubPhase = 3;
        } else {
          cmdMove(vxAlign, 0, getSmoothYawCorrection(khoiDongStartYaw));
        }
      }
      else if (khoiDongSubPhase == 3) {
        if (sensor.dist[1] > 10) {
          cmdMove(0, -28, getSmoothYawCorrection(khoiDongStartYaw));
        } else {
          cmdBrake();
          auton_resetReceiveState();
          khoiDongSubPhase = 4;
        }
      }
      else if (khoiDongSubPhase == 4) {
        cmdMove(0, 0, 0); // Lock stationary
        if (auton_processReceiveBall()) {
          cmdBrake();
          khoiDongStep = 6;
          khoiDongSubPhase = 0;
        }
      }
      break;
    }

    case 6: {
      int spd = khoiDongSteps[5].speed;

      if (khoiDongSubPhase == 0) {
        if (sensor.dist[0] > 10) {
          cmdMove(0, max(spd, 28), getSmoothYawCorrection(khoiDongStartYaw));
        } else {
          cmdBrake();
          khoiDongSubPhase = 1;
        }
      }
      else if (khoiDongSubPhase == 1) {
        if (sensor.dist[0] <= 20) {
          cmdMove(0, -28, getSmoothYawCorrection(khoiDongStartYaw));
        } else {
          cmdBrake();
          khoiDongStep = 7;
          khoiDongSubPhase = 0;
        }
      }
      break;
    }

    case 7: {
      int spd = khoiDongSteps[6].speed;

      if (khoiDongSubPhase == 0) {
        khoiDongTimerMs = millis();
        khoiDongSubPhase = 1;
      }
      else if (khoiDongSubPhase == 1) {
        int vyHold = getDispenseHoldSpeed(sensor.dist[0], 30);
        cmdMove(-spd, vyHold, getSmoothYawCorrection(khoiDongStartYaw));

        uint8_t blackMask = (~sensor.line[0]) & 0x1F;
        if ((millis() - khoiDongTimerMs >= 1000) && (blackMask != 0)) {
          khoiDongSubPhase = 2;
        }
      }
      else if (khoiDongSubPhase == 2) {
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
          vxAlign = -28;
        }

        if (vxAlign == 0) {
          cmdBrake();
          khoiDongSubPhase = 3;
        } else {
          cmdMove(vxAlign, 0, getSmoothYawCorrection(khoiDongStartYaw));
        }
      }
      else if (khoiDongSubPhase == 3) {
        if (sensor.dist[0] > 10) {
          cmdMove(0, 28, getSmoothYawCorrection(khoiDongStartYaw));
        } else {
          cmdBrake();
          khoiDongSubPhase = 4;
        }
      }
      else if (khoiDongSubPhase == 4) {
        if (sensor.dist[0] <= 20) {
          cmdMove(0, -28, getSmoothYawCorrection(khoiDongStartYaw));
        } else {
          cmdBrake();
          auton_resetDispenseState();
          khoiDongSubPhase = 5;
        }
      }
      else if (khoiDongSubPhase == 5) {
        cmdMove(0, 0, 0);
        if (auton_processDispenseBall(1)) {
          cmdBrake();
          khoiDongStep = 8;
          khoiDongSubPhase = 0;
        }
      }
      break;
    }

    case 8: {
      int spd = khoiDongSteps[7].speed;

      if (khoiDongSubPhase == 0) {
        khoiDongTimerMs = millis();
        khoiDongSubPhase = 1;
      }
      else if (khoiDongSubPhase == 1) {
        int vyHold = getDispenseHoldSpeed(sensor.dist[0], 30);
        cmdMove(spd, vyHold, getSmoothYawCorrection(khoiDongStartYaw));

        uint8_t blackMask = (~sensor.line[0]) & 0x1F;
        if ((millis() - khoiDongTimerMs >= 1000) && (blackMask != 0)) {
          khoiDongSubPhase = 2;
        }
      }
      else if (khoiDongSubPhase == 2) {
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
          vxAlign = 28;
        }

        if (vxAlign == 0) {
          cmdBrake();
          khoiDongSubPhase = 3;
        } else {
          cmdMove(vxAlign, 0, getSmoothYawCorrection(khoiDongStartYaw));
        }
      }
      else if (khoiDongSubPhase == 3) {
        if (sensor.dist[0] > 10) {
          cmdMove(0, 28, getSmoothYawCorrection(khoiDongStartYaw));
        } else {
          cmdBrake();
          khoiDongSubPhase = 4;
        }
      }
      else if (khoiDongSubPhase == 4) {
        if (sensor.dist[0] <= 20) {
          cmdMove(0, -28, getSmoothYawCorrection(khoiDongStartYaw));
        } else {
          cmdBrake();
          auton_resetDispenseState();
          khoiDongSubPhase = 5;
        }
      }
      else if (khoiDongSubPhase == 5) {
        cmdMove(0, 0, 0);
        if (auton_processDispenseBall(1)) {
          cmdBrake();
          khoiDongStep = 9;
          khoiDongSubPhase = 0;
        }
      }
      break;
    }

    case 9: {
      int spd = khoiDongSteps[8].speed;

      if (khoiDongSubPhase == 0) {
        khoiDongTimerMs = millis();
        khoiDongSubPhase = 1;
      }
      else if (khoiDongSubPhase == 1) {
        int vyHold = getDispenseHoldSpeed(sensor.dist[0], 30);
        cmdMove(spd, vyHold, getSmoothYawCorrection(khoiDongStartYaw));

        uint8_t blackMask = (~sensor.line[0]) & 0x1F;
        if ((millis() - khoiDongTimerMs >= 1000) && (blackMask != 0)) {
          khoiDongSubPhase = 2;
        }
      }
      else if (khoiDongSubPhase == 2) {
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
          vxAlign = 28;
        }

        if (vxAlign == 0) {
          cmdBrake();
          khoiDongSubPhase = 3;
        } else {
          cmdMove(vxAlign, 0, getSmoothYawCorrection(khoiDongStartYaw));
        }
      }
      else if (khoiDongSubPhase == 3) {
        if (sensor.dist[0] > 10) {
          cmdMove(0, 28, getSmoothYawCorrection(khoiDongStartYaw));
        } else {
          cmdBrake();
          khoiDongSubPhase = 4;
        }
      }
      else if (khoiDongSubPhase == 4) {
        if (sensor.dist[0] <= 20) {
          cmdMove(0, -28, getSmoothYawCorrection(khoiDongStartYaw));
        } else {
          cmdBrake();
          auton_resetDispenseState();
          khoiDongSubPhase = 5;
        }
      }
      else if (khoiDongSubPhase == 5) {
        cmdMove(0, 0, 0);
        if (auton_processDispenseBall(1)) {
          cmdBrake();
          khoiDongStep = 10;
          khoiDongSubPhase = 0;
        }
      }
      break;
    }

    case 10: {
      int spd = khoiDongSteps[9].speed;
      unsigned long durationMs = (unsigned long)(khoiDongSteps[9].timeSec * 1000.0f);

      if (khoiDongSubPhase == 0) {
        khoiDongTimerMs = millis();
        khoiDongSubPhase = 1;
      }
      else if (khoiDongSubPhase == 1) {
        if (millis() - khoiDongTimerMs < durationMs) {
          cmdMove(0, -spd, getSmoothYawCorrection(khoiDongStartYaw));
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

void runProgram_ChonDiemDen() { runProgram_ChuongTrinhChuan(); }
void runProgram_Test1()       { runProgram_ChuongTrinhChuan(); }
void runProgram_Test2()       { runProgram_ChuongTrinhChuan(); }
void runProgram_Test3()       { runProgram_ChuongTrinhChuan(); }
void runProgram_CircleConstantHeading() {}

void runProgram_TestMotor() {
  if (!comp_isActive()) {
    testMotorPhase = 0;
    testMotorTimerMs = 0;
    testMotorActiveWheel = 0;
    return;
  }

  int spd = 35; // Default PWM test speed

  unsigned long now = millis();

  switch (testMotorPhase) {
    case 0:
      testMotorTimerMs = now;
      testMotorPhase = 1;
      break;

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

    case 2:
      testMotorActiveWheel = 0;
      cmdBrake();
      if (now - testMotorTimerMs >= 500) {
        testMotorTimerMs = now;
        testMotorPhase = 3;
      }
      break;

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

    case 4:
      testMotorActiveWheel = 0;
      cmdBrake();
      if (now - testMotorTimerMs >= 500) {
        testMotorTimerMs = now;
        testMotorPhase = 5;
      }
      break;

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

    case 6:
      testMotorActiveWheel = 0;
      cmdBrake();
      if (now - testMotorTimerMs >= 500) {
        testMotorTimerMs = now;
        testMotorPhase = 7;
      }
      break;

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

    case 8:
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