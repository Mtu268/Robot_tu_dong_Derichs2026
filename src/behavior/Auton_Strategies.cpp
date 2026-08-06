#include "behavior/Auton_Manager.h"
#include "NavMap.h"
#include "config/global_sync.h"

const float WHEEL_CIRCUMFERENCE_CM = 30.1592f; 
const float TICKS_PER_CM           = 20.3718f; 

#define GATE_RELAY        0  
#define NET_RELAY         1  

void movePreciseRotations(float fl, float fr, float rl, float rr) {
  cmdRotW_Onboard(fl, fr, rl, rr);
}

void cmdMoveDistanceCM(float dx_cm, float dy_cm, float speed_cms) {
  float distFL = dy_cm + dx_cm;
  float distFR = dy_cm - dx_cm;
  float distRL = dy_cm - dx_cm;
  float distRR = dy_cm + dx_cm;

  float rotFL = distFL * TICKS_PER_CM;
  float rotFR = distFR * TICKS_PER_CM;
  float rotRL = distRL * TICKS_PER_CM;
  float rotRR = distRR * TICKS_PER_CM;

  movePreciseRotations(rotFL / 614.4f, rotFR / 614.4f, rotRL / 614.4f, rotRR / 614.4f);
}

static int  ballCount = 0;              
static int  targetDropNeeded = 0;      
static bool prevInternalSensorState = false;
static unsigned long countdownTimer = 0; 

// ============================================================
//  1. CHUONG TRINH CHUAN
// ============================================================
void runProgram_ChuongTrinhChuan() {
  int speed = constrain(params.baseSpeed, 0, params.maxSpeed);
  char buf[21];

  switch (subStep) {
    case 0:
      nav_setYawRef(0.0f);
      if (nav_move_to_virtual_node(1600.0f, 5400.0f, speed)) {
        subStep = 1; 
        stateTimer = millis();
      }
      break;

    case 1:
      if (millis() - stateTimer > 200) {
        turnCtrl.begin(270.0f); 
        subStep = 2;
      }
      break;

    case 2:
      if (turnCtrl.isDone()) {
        nav_setYawRef(270.0f);
        subStep = 3;
        stateTimer = millis();
      }
      break;

    case 3: {
      nav_followLine(speed);
      static bool reachedSlope = false;
      if (sensor.pitch > 5.0f) reachedSlope = true;
      if (reachedSlope && (sensor.pitch < 2.0f) && junction_detect()) {
        cmdBrake();
        reachedSlope = false;
        phys_x = 960.0f;
        phys_y = 4000.0f;
        subStep = 4;
        stateTimer = millis();
      }
      break;
    }

    case 4: {
      float yawErr = 270.0f - sensor.yaw;
      while (yawErr > 180.0f)  yawErr -= 360.0f;
      while (yawErr < -180.0f) yawErr += 360.0f;
      int rot = constrain((int)(-yawErr * 1.8f), -80, 80);
      cmdMove(-speed, 0, rot); 
      if (sensor.dist[2] < 150 || io_ext.limit[1]) {
        cmdBrake();
        subStep = 5;
        stateTimer = millis();
      }
      break;
    }

    case 5:
      nav_followLine(speed);
      if (sensor.dist[0] < params.stopPoleDist || io_ext.limit[0]) {
        cmdBrake();
        
        if (io_ext.proximity[2]) {
          targetDropNeeded = 0; 
        } else if (io_ext.proximity[1]) {
          targetDropNeeded = 1; 
        } else if (io_ext.proximity[0]) {
          targetDropNeeded = 2; 
        } else {
          targetDropNeeded = 3; 
        }

        ballCount = 0;
        prevInternalSensorState = (digitalRead(BALL_RECEIVE_PIN) == LOW);
        
        if (targetDropNeeded > 0) {
          setRuloSpeed(params.ruloSpeed); 
          subStep = 6;
          stateTimer = millis();
        } else {
          setRuloSpeed(0);
          subStep = 7; 
          stateTimer = millis();
        }
      }
      break;

    case 6: {
      bool currentInternalState = (digitalRead(BALL_RECEIVE_PIN) == LOW);
      if (currentInternalState && !prevInternalSensorState) {
        ballCount++;
      }
      prevInternalSensorState = currentInternalState;

      if (ballCount >= targetDropNeeded || (millis() - stateTimer > (unsigned long)(targetDropNeeded * 3500))) {
        setRuloSpeed(0); 
        subStep = 7;
        stateTimer = millis();
      }
      break;
    }

    case 7: {
      float yawErr = 270.0f - sensor.yaw;
      while (yawErr > 180.0f)  yawErr -= 360.0f;
      while (yawErr < -180.0f) yawErr += 360.0f;
      int rot = constrain((int)(-yawErr * 1.8f), -80, 80);
      cmdMove(0, -speed, rot); 
      if (sensor.dist[1] < params.stopReceiveDist || io_ext.limit[2]) {
        cmdBrake();
        setRelay(GATE_RELAY, true);
        setRelay(NET_RELAY, true);
        subStep = 8;
        stateTimer = millis();
      }
      break;
    }

    case 8:
      if (digitalRead(BALL_RECEIVE_PIN) == LOW || io_ext.proximity[3]) {
        countdownTimer = millis();
        subStep = 9;
      }
      break;

    case 9: {
      unsigned long elapsed = millis() - countdownTimer;
      int timeLeft = params.receiveTimeSec - (elapsed / 1000);
      
      if (xSemaphoreTake(i2cMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
        lcd.setCursor(0, 3);
        snprintf(buf, 21, "Net Close In: %2ds  ", timeLeft > 0 ? timeLeft : 0);
        lcd.print(buf);
        xSemaphoreGive(i2cMutex);
      }
      
      if (elapsed >= (params.receiveTimeSec * 1000)) {
        setRelay(GATE_RELAY, false);
        setRelay(NET_RELAY, false); 
        subStep = 10;
        stateTimer = millis();
      }
      break;
    }

    case 10:
      nav_followLine(speed);
      if (sensor.dist[0] < params.stopPoleDist) {
        cmdBrake();
        
        if (io_ext.proximity[2]) {
          targetDropNeeded = 0;
        } else if (io_ext.proximity[1]) {
          targetDropNeeded = 1;
        } else if (io_ext.proximity[0]) {
          targetDropNeeded = 2;
        } else {
          targetDropNeeded = 3;
        }

        ballCount = 0;
        prevInternalSensorState = (digitalRead(BALL_RECEIVE_PIN) == LOW);

        if (targetDropNeeded > 0) {
          setRuloSpeed(params.ruloSpeed);
          subStep = 11;
          stateTimer = millis();
        } else {
          setRuloSpeed(0);
          subStep = 12;
          stateTimer = millis();
        }
      }
      break;

    case 11: {
      bool currentInternalState = (digitalRead(BALL_RECEIVE_PIN) == LOW);
      if (currentInternalState && !prevInternalSensorState) {
        ballCount++;
      }
      prevInternalSensorState = currentInternalState;

      if (ballCount >= targetDropNeeded || (millis() - stateTimer > (unsigned long)(targetDropNeeded * 3500))) {
        setRuloSpeed(0);
        subStep = 12;
        stateTimer = millis();
      }
      break;
    }

    case 12: {
      float yawErr = 270.0f - sensor.yaw;
      while (yawErr > 180.0f)  yawErr -= 360.0f;
      while (yawErr < -180.0f) yawErr += 360.0f;
      int rot = constrain((int)(-yawErr * 2.0f), -85, 85);
      float bucTarget = (float)params.bucKeepDist; 
      float bucErr = bucTarget - sensor.dist[0];
      int vy = constrain((int)(bucErr * 0.4f), -45, 45); 
      int vx = speed; 
      cmdMove(vx, vy, rot); 
      if (junction_detect()) {
        cmdBrake();
        
        if (io_ext.proximity[2]) {
          targetDropNeeded = 0;
        } else if (io_ext.proximity[1]) {
          targetDropNeeded = 1;
        } else if (io_ext.proximity[0]) {
          targetDropNeeded = 2;
        } else {
          targetDropNeeded = 3;
        }

        ballCount = 0;
        prevInternalSensorState = (digitalRead(BALL_RECEIVE_PIN) == LOW);

        if (targetDropNeeded > 0) {
          setRuloSpeed(params.ruloSpeed);
          subStep = 13;
          stateTimer = millis();
        } else {
          setRuloSpeed(0);
          subStep = 14;
          stateTimer = millis();
        }
      }
      break;
    }

    case 13: {
      bool currentInternalState = (digitalRead(BALL_RECEIVE_PIN) == LOW);
      if (currentInternalState && !prevInternalSensorState) {
        ballCount++;
      }
      prevInternalSensorState = currentInternalState;

      if (ballCount >= targetDropNeeded || (millis() - stateTimer > (unsigned long)(targetDropNeeded * 3500))) {
        setRuloSpeed(0);
        subStep = 14;
        stateTimer = millis();
      }
      break;
    }

    case 14:
      nav_followLine(speed);
      if (sensor.dist[0] < params.stopPoleDist || junction_detect()) {
        cmdBrake();
        subStep = 15;
        stateTimer = millis();
      }
      break;

    case 15: {
      float yawErr = 270.0f - sensor.yaw;
      while (yawErr > 180.0f)  yawErr -= 360.0f;
      while (yawErr < -180.0f) yawErr += 360.0f;
      int rot = constrain((int)(-yawErr * 1.8f), -80, 80);
      float bucTarget = (float)params.bucKeepDist;
      float bucErr = bucTarget - sensor.dist[0];
      int vy = constrain((int)(bucErr * 0.4f), -45, 45); 
      int vx = speed; 
      cmdMove(vx, vy, rot);
      if (digitalRead(POLE_CHECK_PIN) == HIGH) {
        cmdBrake();
        setRuloSpeed(params.ruloSpeed);
        stateTimer = millis();
        subStep = 16;
      }
      break;
    }

    case 16:
      if (millis() - stateTimer > 1500) {
        setRuloSpeed(0);
        subStep = 17;
        stateTimer = millis();
      }
      break;

    case 17: {
      float yawErr = 270.0f - sensor.yaw;
      while (yawErr > 180.0f)  yawErr -= 360.0f;
      while (yawErr < -180.0f) yawErr += 360.0f;
      int rot = constrain((int)(-yawErr * 1.8f), -80, 80);
      cmdMove(0, -speed, rot); 
      if (sensor.dist[1] < params.stopReceiveDist || io_ext.limit[2]) {
        cmdBrake();
        setRuloSpeed(0);
        setRelay(0, false);
        setRelay(1, false);
        comp_reset();
      }
      break;
    }

    default:
      cmdBrake();
      setRuloSpeed(0);
      setRelay(0, false);
      setRelay(1, false);
      comp_reset();
      break;
  }
}

// ============================================================
//  2. DANH NHANH THANG NHANH
// ============================================================
static int  dntnEjectedCount = 0;
static int  dntnRemainingBalls = 0;
static bool dntnPrevInternalSensor = false;
static unsigned long dntnCountdownTimer = 0;

void runProgram_DanhNhanhThangNhanh() {
  int speed = constrain(params.baseSpeed, 0, params.maxSpeed);
  char buf[21];

  switch (subStep) {
    case 0:
      nav_setYawRef(0.0f);
      if (nav_move_to_virtual_node(1600.0f, 5400.0f, speed)) {
        subStep = 1;
        stateTimer = millis();
      }
      break;

    case 1:
      if (millis() - stateTimer > 200) {
        turnCtrl.begin(270.0f); 
        subStep = 2;
      }
      break;

    case 2:
      if (turnCtrl.isDone()) {
        nav_setYawRef(270.0f);
        subStep = 3;
        stateTimer = millis();
      }
      break;

    case 3: {
      nav_followLine(speed);
      static bool reachedSlope = false;
      if (sensor.pitch > 5.0f) reachedSlope = true;
      if (reachedSlope && (sensor.pitch < 2.0f) && junction_detect()) {
        cmdBrake();
        reachedSlope = false;
        phys_x = 960.0f; phys_y = 4000.0f;
        subStep = 4;
        stateTimer = millis();
      }
      break;
    }

    case 4: {
      float yawErr = 270.0f - sensor.yaw;
      while (yawErr > 180.0f)  yawErr -= 360.0f;
      while (yawErr < -180.0f) yawErr += 360.0f;
      int rot = constrain((int)(-yawErr * 1.8f), -80, 80);
      cmdMove(0, -speed, rot); 
      if (sensor.dist[1] < params.stopReceiveDist || io_ext.limit[2]) {
        cmdBrake();
        setRelay(GATE_RELAY, true);
        setRelay(NET_RELAY, true);
        subStep = 5;
        stateTimer = millis();
      }
      break;
    }

    case 5:
      if (digitalRead(BALL_RECEIVE_PIN) == LOW || io_ext.proximity[3]) {
        dntnCountdownTimer = millis();
        subStep = 6;
      }
      break;

    case 6: {
      unsigned long elapsed = millis() - dntnCountdownTimer;
      int timeLeft = params.receiveTimeSec - (elapsed / 1000);
      
      if (xSemaphoreTake(i2cMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
        lcd.setCursor(0, 3);
        snprintf(buf, 21, "Net Close In: %2ds  ", timeLeft > 0 ? timeLeft : 0);
        lcd.print(buf);
        xSemaphoreGive(i2cMutex);
      }
      
      if (elapsed >= (params.receiveTimeSec * 1000)) {
        setRelay(GATE_RELAY, false);
        setRelay(NET_RELAY, false); 
        dntnRemainingBalls = 3; 
        subStep = 7;
        stateTimer = millis();
      }
      break;
    }

    case 7:
      nav_followLine(speed);
      if (sensor.dist[0] < params.stopPoleDist || io_ext.limit[0]) {
        cmdBrake();
        if (io_ext.proximity[2]) {
          subStep = 9; 
        } else if (dntnRemainingBalls > 0) {
          dntnEjectedCount = 0;
          dntnPrevInternalSensor = (digitalRead(BALL_RECEIVE_PIN) == LOW);
          setRuloSpeed(params.ruloSpeed);
          subStep = 8;
          stateTimer = millis();
        } else {
          subStep = 15; 
        }
      }
      break;

    case 8: {
      bool currentSens = (digitalRead(BALL_RECEIVE_PIN) == LOW);
      if (currentSens && !dntnPrevInternalSensor) {
        dntnEjectedCount++;
      }
      dntnPrevInternalSensor = currentSens;

      if (dntnEjectedCount >= 1 || (millis() - stateTimer > 3000)) {
        setRuloSpeed(0);
        dntnRemainingBalls--;
        subStep = 9;
        stateTimer = millis();
      }
      break;
    }

    case 9:
      if (dntnRemainingBalls > 0) {
        subStep = 10; 
      } else {
        subStep = 15; 
      }
      break;

    case 10: {
      float yawErr = 270.0f - sensor.yaw;
      while (yawErr > 180.0f)  yawErr -= 360.0f;
      while (yawErr < -180.0f) yawErr += 360.0f;
      int rot = constrain((int)(-yawErr * 2.0f), -85, 85);
      float bucTarget = (float)params.bucKeepDist; 
      float bucErr = bucTarget - sensor.dist[0];
      int vy = constrain((int)(bucErr * 0.4f), -45, 45); 
      int vx = speed; 
      cmdMove(vx, vy, rot); 
      if (junction_detect()) {
        cmdBrake();
        
        if (io_ext.proximity[2]) {
          subStep = 12; 
        } else if (dntnRemainingBalls > 0) {
          dntnEjectedCount = 0;
          dntnPrevInternalSensor = (digitalRead(BALL_RECEIVE_PIN) == LOW);
          setRuloSpeed(params.ruloSpeed);
          subStep = 11;
          stateTimer = millis();
        } else {
          subStep = 15; 
        }
      }
      break;
    }

    case 11: {
      bool currentSens = (digitalRead(BALL_RECEIVE_PIN) == LOW);
      if (currentSens && !dntnPrevInternalSensor) {
        dntnEjectedCount++;
      }
      dntnPrevInternalSensor = currentSens;

      if (dntnEjectedCount >= 1 || (millis() - stateTimer > 3000)) {
        setRuloSpeed(0);
        dntnRemainingBalls--;
        subStep = 12;
        stateTimer = millis();
      }
      break;
    }

    case 12:
      if (dntnRemainingBalls > 0) {
        subStep = 13; 
      } else {
        subStep = 15; 
      }
      break;

    case 13: {
      float yawErr = 270.0f - sensor.yaw;
      while (yawErr > 180.0f)  yawErr -= 360.0f;
      while (yawErr < -180.0f) yawErr += 360.0f;
      int rot = constrain((int)(-yawErr * 1.8f), -80, 80);
      float bucTarget = (float)params.bucKeepDist;
      float bucErr = bucTarget - sensor.dist[0];
      int vy = constrain((int)(bucErr * 0.4f), -45, 45); 
      int vx = speed; 
      cmdMove(vx, vy, rot);
      if (digitalRead(POLE_CHECK_PIN) == HIGH || sensor.dist[0] < params.stopPoleDist) {
        cmdBrake();
        
        if (io_ext.proximity[2]) {
          subStep = 15; 
        } else if (dntnRemainingBalls > 0) {
          dntnEjectedCount = 0;
          dntnPrevInternalSensor = (digitalRead(BALL_RECEIVE_PIN) == LOW);
          setRuloSpeed(params.ruloSpeed);
          subStep = 14;
          stateTimer = millis();
        } else {
          subStep = 15;
        }
      }
      break;
    }

    case 14: {
      bool currentSens = (digitalRead(BALL_RECEIVE_PIN) == LOW);
      if (currentSens && !dntnPrevInternalSensor) {
        dntnEjectedCount++;
      }
      dntnPrevInternalSensor = currentSens;

      if (dntnEjectedCount >= 1 || (millis() - stateTimer > 3000)) {
        setRuloSpeed(0);
        dntnRemainingBalls--;
        subStep = 15;
        stateTimer = millis();
      }
      break;
    }

    case 15: {
      float yawErr = 270.0f - sensor.yaw;
      while (yawErr > 180.0f)  yawErr -= 360.0f;
      while (yawErr < -180.0f) yawErr += 360.0f;
      int rot = constrain((int)(-yawErr * 1.8f), -80, 80);
      cmdMove(0, -speed, rot); 
      if (sensor.dist[1] < params.stopReceiveDist || io_ext.limit[2]) {
        cmdBrake();
        setRuloSpeed(0);
        setRelay(0, false);
        setRelay(1, false);
        comp_reset();
      }
      break;
    }

    default:
      cmdBrake();
      setRuloSpeed(0);
      setRelay(0, false);
      setRelay(1, false);
      comp_reset();
      break;
  }
}

// ============================================================
//  3. KHOI DONG LAI
// ============================================================
static int  kdlEjectedCount = 0;
static int  kdlTargetDropNeeded = 0;
static bool kdlPrevInternalSensor = false;
static unsigned long kdlCountdownTimer = 0;

void runProgram_KhoiDongLai() {
  int speed = constrain(params.baseSpeed, 0, params.maxSpeed);
  char buf[21];

  switch (subStep) {
    case 0:
      nav_setYawRef(0.0f);
      if (nav_move_to_virtual_node(1600.0f, 5400.0f, speed)) {
        subStep = 1;
        stateTimer = millis();
      }
      break;

    case 1:
      if (millis() - stateTimer > 200) {
        turnCtrl.begin(270.0f); 
        subStep = 2;
      }
      break;

    case 2:
      if (turnCtrl.isDone()) {
        nav_setYawRef(270.0f);
        subStep = 3;
        stateTimer = millis();
      }
      break;

    case 3: {
      nav_followLine(speed);
      static bool reachedSlope = false;
      if (sensor.pitch > 5.0f) reachedSlope = true;
      if (reachedSlope && (sensor.pitch < 2.0f) && junction_detect()) {
        cmdBrake();
        reachedSlope = false;
        phys_x = 960.0f; phys_y = 4000.0f;
        subStep = 4; 
        stateTimer = millis();
      }
      break;
    }

    case 4: {
      float yawErr = 270.0f - sensor.yaw;
      while (yawErr > 180.0f)  yawErr -= 360.0f;
      while (yawErr < -180.0f) yawErr += 360.0f;
      int rot = constrain((int)(-yawErr * 1.8f), -80, 80);

      if (selectedKho == 0) {
        cmdMove(0, -speed, rot);
      } else {
        cmdMove(speed, -speed, rot);
      }

      if (sensor.dist[1] < params.stopReceiveDist || io_ext.limit[2]) {
        cmdBrake();
        setRelay(GATE_RELAY, true);
        setRelay(NET_RELAY, true);
        subStep = 5;
        stateTimer = millis();
      }
      break;
    }

    case 5:
      if (digitalRead(BALL_RECEIVE_PIN) == LOW || io_ext.proximity[3]) {
        kdlCountdownTimer = millis();
        subStep = 6;
      }
      break;

    case 6: {
      unsigned long elapsed = millis() - kdlCountdownTimer;
      int timeLeft = params.receiveTimeSec - (elapsed / 1000);
      
      if (xSemaphoreTake(i2cMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
        lcd.setCursor(0, 3);
        snprintf(buf, 21, "Net Close In: %2ds  ", timeLeft > 0 ? timeLeft : 0);
        lcd.print(buf);
        xSemaphoreGive(i2cMutex);
      }
      
      if (elapsed >= (params.receiveTimeSec * 1000)) {
        setRelay(GATE_RELAY, false);
        setRelay(NET_RELAY, false); 
        subStep = 7; 
        stateTimer = millis();
      }
      break;
    }

    case 7:
      nav_followLine(speed);
      if (sensor.dist[0] < params.stopPoleDist || io_ext.limit[0]) {
        cmdBrake();
        
        if (io_ext.proximity[2]) {
          kdlTargetDropNeeded = 0; 
        } else if (io_ext.proximity[1]) {
          kdlTargetDropNeeded = 1; 
        } else if (io_ext.proximity[0]) {
          kdlTargetDropNeeded = 2; 
        } else {
          kdlTargetDropNeeded = 3; 
        }

        kdlEjectedCount = 0;
        kdlPrevInternalSensor = (digitalRead(BALL_RECEIVE_PIN) == LOW);
        
        if (kdlTargetDropNeeded > 0) {
          setRuloSpeed(params.ruloSpeed); 
          subStep = 8;
          stateTimer = millis();
        } else {
          setRuloSpeed(0);
          subStep = 9; 
          stateTimer = millis();
        }
      }
      break;

    case 8: {
      bool currentSens = (digitalRead(BALL_RECEIVE_PIN) == LOW);
      if (currentSens && !kdlPrevInternalSensor) {
        kdlEjectedCount++;
      }
      kdlPrevInternalSensor = currentSens;

      if (kdlEjectedCount >= kdlTargetDropNeeded || (millis() - stateTimer > (unsigned long)(kdlTargetDropNeeded * 3500))) {
        setRuloSpeed(0); 
        subStep = 9;
        stateTimer = millis();
      }
      break;
    }

    case 9: {
      float yawErr = 270.0f - sensor.yaw;
      while (yawErr > 180.0f)  yawErr -= 360.0f;
      while (yawErr < -180.0f) yawErr += 360.0f;
      int rot = constrain((int)(-yawErr * 2.0f), -85, 85);
      float bucTarget = (float)params.bucKeepDist; 
      float bucErr = bucTarget - sensor.dist[0];
      int vy = constrain((int)(bucErr * 0.4f), -45, 45); 
      int vx = speed; 
      cmdMove(vx, vy, rot); 
      if (junction_detect()) {
        cmdBrake();
        
        if (io_ext.proximity[2]) {
          kdlTargetDropNeeded = 0;
        } else if (io_ext.proximity[1]) {
          kdlTargetDropNeeded = 1;
        } else if (io_ext.proximity[0]) {
          kdlTargetDropNeeded = 2;
        } else {
          kdlTargetDropNeeded = 3;
        }

        kdlEjectedCount = 0;
        kdlPrevInternalSensor = (digitalRead(BALL_RECEIVE_PIN) == LOW);

        if (kdlTargetDropNeeded > 0) {
          setRuloSpeed(params.ruloSpeed);
          subStep = 10;
          stateTimer = millis();
        } else {
          setRuloSpeed(0);
          subStep = 11;
          stateTimer = millis();
        }
      }
      break;
    }

    case 10: {
      bool currentSens = (digitalRead(BALL_RECEIVE_PIN) == LOW);
      if (currentSens && !kdlPrevInternalSensor) {
        kdlEjectedCount++;
      }
      kdlPrevInternalSensor = currentSens;

      if (kdlEjectedCount >= kdlTargetDropNeeded || (millis() - stateTimer > (unsigned long)(kdlTargetDropNeeded * 3500))) {
        setRuloSpeed(0);
        subStep = 11;
        stateTimer = millis();
      }
      break;
    }

    case 11: {
      float yawErr = 270.0f - sensor.yaw;
      while (yawErr > 180.0f)  yawErr -= 360.0f;
      while (yawErr < -180.0f) yawErr += 360.0f;
      int rot = constrain((int)(-yawErr * 1.8f), -80, 80);
      float bucTarget = (float)params.bucKeepDist;
      float bucErr = bucTarget - sensor.dist[0];
      int vy = constrain((int)(bucErr * 0.4f), -45, 45); 
      int vx = speed; 
      cmdMove(vx, vy, rot);
      if (digitalRead(POLE_CHECK_PIN) == HIGH || sensor.dist[0] < params.stopPoleDist) {
        cmdBrake();
        
        if (io_ext.proximity[2]) {
          kdlTargetDropNeeded = 0;
        } else if (io_ext.proximity[1]) {
          kdlTargetDropNeeded = 1;
        } else if (io_ext.proximity[0]) {
          kdlTargetDropNeeded = 2;
        } else {
          kdlTargetDropNeeded = 3;
        }

        kdlEjectedCount = 0;
        kdlPrevInternalSensor = (digitalRead(BALL_RECEIVE_PIN) == LOW);

        if (kdlTargetDropNeeded > 0) {
          setRuloSpeed(params.ruloSpeed);
          subStep = 12;
          stateTimer = millis();
        } else {
          setRuloSpeed(0);
          subStep = 13;
          stateTimer = millis();
        }
      }
      break;
    }

    case 12: {
      bool currentSens = (digitalRead(BALL_RECEIVE_PIN) == LOW);
      if (currentSens && !kdlPrevInternalSensor) {
        kdlEjectedCount++;
      }
      kdlPrevInternalSensor = currentSens;

      if (kdlEjectedCount >= kdlTargetDropNeeded || (millis() - stateTimer > (unsigned long)(kdlTargetDropNeeded * 3500))) {
        setRuloSpeed(0);
        subStep = 13;
        stateTimer = millis();
      }
      break;
    }

    case 13: {
      float yawErr = 270.0f - sensor.yaw;
      while (yawErr > 180.0f)  yawErr -= 360.0f;
      while (yawErr < -180.0f) yawErr += 360.0f;
      int rot = constrain((int)(-yawErr * 1.8f), -80, 80);
      cmdMove(0, -speed, rot); 
      if (sensor.dist[1] < params.stopReceiveDist || io_ext.limit[2]) {
        cmdBrake();
        setRuloSpeed(0);
        setRelay(0, false);
        setRelay(1, false);
        comp_reset();
      }
      break;
    }

    default:
      cmdBrake();
      setRuloSpeed(0);
      setRelay(0, false);
      setRelay(1, false);
      comp_reset();
      break;
  }
}

// ============================================================
//  4. CHON DIEM DEN
// ============================================================
static int cddQueue[6] = {0};
static int cddQueueLen = 0;
static int cddQueueIdx = 0;
static int cddTargetDropNeeded = 0;
static int cddEjectedCount = 0;
static bool cddPrevInternalSens = false;
static int cddLastPoleVisited = 1;

void runProgram_ChonDiemDen() {
  int speed = constrain(params.baseSpeed, 0, params.maxSpeed);

  switch (subStep) {
    case 0: {
      cddQueueLen = 0;
      cddQueueIdx = 0;
      for (int i = 0; i < 6; i++) {
        if (selectedPoles[i]) {
          cddQueue[cddQueueLen++] = i + 1; 
        }
      }

      if (cddQueueLen == 0) {
        Serial.println("[AUTON_CDD] Khong co tru nao duoc chon! Reset.");
        comp_reset();
        return;
      }

      nav_setYawRef(0.0f);
      if (nav_move_to_virtual_node(1600.0f, 5400.0f, speed)) {
        subStep = 1;
        stateTimer = millis();
      }
      break;
    }

    case 1:
      if (millis() - stateTimer > 200) {
        turnCtrl.begin(270.0f); 
        subStep = 2;
      }
      break;

    case 2:
      if (turnCtrl.isDone()) {
        nav_setYawRef(270.0f);
        subStep = 3;
        stateTimer = millis();
      }
      break;

    case 3: {
      nav_followLine(speed);
      static bool reachedSlope = false;
      if (sensor.pitch > 5.0f) reachedSlope = true;
      if (reachedSlope && (sensor.pitch < 2.0f) && junction_detect()) {
        cmdBrake();
        reachedSlope = false;
        phys_x = 960.0f; phys_y = 4000.0f;
        subStep = 4; 
        stateTimer = millis();
      }
      break;
    }

    case 4: {
      int currentTargetPole = cddQueue[cddQueueIdx];
      cddLastPoleVisited = currentTargetPole; 

      float yawErr = 270.0f - sensor.yaw;
      while (yawErr > 180.0f)  yawErr -= 360.0f;
      while (yawErr < -180.0f) yawErr += 360.0f;
      int rot = constrain((int)(-yawErr * 1.8f), -80, 80);

      nav_followLine(speed);

      if (sensor.dist[0] < params.stopPoleDist || io_ext.limit[0] || junction_detect()) {
        cmdBrake();

        if (io_ext.proximity[2]) {
          cddTargetDropNeeded = 0; 
        } else if (io_ext.proximity[1]) {
          cddTargetDropNeeded = 1; 
        } else if (io_ext.proximity[0]) {
          cddTargetDropNeeded = 2; 
        } else {
          cddTargetDropNeeded = 3; 
        }

        cddEjectedCount = 0;
        cddPrevInternalSens = (digitalRead(BALL_RECEIVE_PIN) == LOW);

        if (cddTargetDropNeeded > 0) {
          setRuloSpeed(params.ruloSpeed);
          subStep = 5;
          stateTimer = millis();
        } else {
          setRuloSpeed(0);
          subStep = 6; 
          stateTimer = millis();
        }
      }
      break;
    }

    case 5: {
      bool currentSens = (digitalRead(BALL_RECEIVE_PIN) == LOW);
      if (currentSens && !cddPrevInternalSens) {
        cddEjectedCount++;
      }
      cddPrevInternalSens = currentSens;

      if (cddEjectedCount >= cddTargetDropNeeded || (millis() - stateTimer > (unsigned long)(cddTargetDropNeeded * 3500))) {
        setRuloSpeed(0);
        subStep = 6;
        stateTimer = millis();
      }
      break;
    }

    case 6: {
      cddQueueIdx++;
      if (cddQueueIdx < cddQueueLen) {
        subStep = 4; 
        stateTimer = millis();
      } else {
        subStep = 7; 
        stateTimer = millis();
      }
      break;
    }

    case 7: {
      float yawErr = 270.0f - sensor.yaw;
      while (yawErr > 180.0f)  yawErr -= 360.0f;
      while (yawErr < -180.0f) yawErr += 360.0f;
      int rot = constrain((int)(-yawErr * 1.8f), -80, 80);

      if (cddLastPoleVisited <= 3) {
        cmdMove(0, -speed, rot);
      } 
      else {
        cmdMove(speed, -speed, rot);
      }

      if (sensor.dist[1] < params.stopReceiveDist || io_ext.limit[2]) {
        cmdBrake();
        setRuloSpeed(0);
        setRelay(0, false);
        setRelay(1, false);
        comp_reset();
      }
      break;
    }

    default:
      cmdBrake();
      setRuloSpeed(0);
      setRelay(0, false);
      setRelay(1, false);
      comp_reset();
      break;
  }
}

// ============================================================
//  5. TEST 1
// ============================================================
void runProgram_Test1() {
  int speed = constrain(params.baseSpeed, 0, params.maxSpeed);
  char buf[21];

  switch (subStep) {
    case 0:
      nav_setYawRef(0.0f);
      if (nav_move_to_virtual_node(1600.0f, 5400.0f, speed)) {
        subStep = 1;
        stateTimer = millis();
      }
      break;

    case 1:
      if (millis() - stateTimer > 200) {
        turnCtrl.begin(270.0f); 
        subStep = 2;
      }
      break;

    case 2:
      if (turnCtrl.isDone()) {
        nav_setYawRef(270.0f);
        subStep = 3;
        stateTimer = millis();
      }
      break;

    case 3: {
      nav_followLine(speed);
      static bool reachedSlope = false;
      if (sensor.pitch > 5.0f) reachedSlope = true;
      if (reachedSlope && (sensor.pitch < 2.0f) && junction_detect()) {
        cmdBrake();
        reachedSlope = false;
        phys_x = 960.0f; phys_y = 4000.0f;
        subStep = 4;
        stateTimer = millis();
      }
      break;
    }

    case 4: {
      float yawErr = 270.0f - sensor.yaw;
      while (yawErr > 180.0f)  yawErr -= 360.0f;
      while (yawErr < -180.0f) yawErr += 360.0f;
      int rot = constrain((int)(-yawErr * 1.8f), -80, 80);
      cmdMove(-speed, 0, rot); 
      if (sensor.dist[2] < 150 || io_ext.limit[1]) {
        cmdBrake();
        subStep = 5;
        stateTimer = millis();
      }
      break;
    }

    case 5:
      nav_followLine(speed);
      if (sensor.dist[0] < params.stopPoleDist || io_ext.limit[0]) {
        cmdBrake();
        setRuloSpeed(params.ruloSpeed);
        stateTimer = millis();
        subStep = 6;
      }
      break;

    case 6:
      if (millis() - stateTimer > 5000) {
        setRuloSpeed(0);
        subStep = 7;
        stateTimer = millis();
      }
      break;

    case 7: {
      float yawErr = 270.0f - sensor.yaw;
      while (yawErr > 180.0f)  yawErr -= 360.0f;
      while (yawErr < -180.0f) yawErr += 360.0f;
      int rot = constrain((int)(-yawErr * 1.8f), -80, 80);
      cmdMove(0, -speed, rot); 
      if (sensor.dist[1] < params.stopReceiveDist || io_ext.limit[2]) {
        cmdBrake();
        setRelay(GATE_RELAY, true);
        setRelay(NET_RELAY, true);
        countdownTimer = millis();
        subStep = 8;
      }
      break;
    }

    case 8: {
      unsigned long elapsed = millis() - countdownTimer;
      int timeLeft = params.receiveTimeSec - (elapsed / 1000);
      
      if (xSemaphoreTake(i2cMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
        lcd.setCursor(0, 3);
        snprintf(buf, 21, "Net Close In: %2ds  ", timeLeft > 0 ? timeLeft : 0);
        lcd.print(buf);
        xSemaphoreGive(i2cMutex);
      }
      
      if (elapsed >= (params.receiveTimeSec * 1000)) {
        setRelay(GATE_RELAY, false);
        setRelay(NET_RELAY, false); 
        subStep = 9;
        stateTimer = millis();
      }
      break;
    }

    case 9:
      nav_followLine(speed);
      if (sensor.dist[0] < params.stopPoleDist) {
        cmdBrake();
        setRuloSpeed(params.ruloSpeed);
        stateTimer = millis();
        subStep = 10;
      }
      break;

    case 10:
      if (millis() - stateTimer > 5000) {
        setRuloSpeed(0);
        subStep = 11;
        stateTimer = millis();
      }
      break;

    case 11: {
      float yawErr = 270.0f - sensor.yaw;
      while (yawErr > 180.0f)  yawErr -= 360.0f;
      while (yawErr < -180.0f) yawErr += 360.0f;
      int rot = constrain((int)(-yawErr * 2.0f), -85, 85);
      float bucTarget = (float)params.bucKeepDist; 
      float bucErr = bucTarget - sensor.dist[0];
      int vy = constrain((int)(bucErr * 0.4f), -45, 45); 
      int vx = speed; 
      cmdMove(vx, vy, rot); 
      if (junction_detect()) {
        cmdBrake();
        setRuloSpeed(params.ruloSpeed);
        stateTimer = millis();
        subStep = 12;
      }
      break;
    }

    case 12:
      if (millis() - stateTimer > 5000) {
        setRuloSpeed(0);
        subStep = 13;
        stateTimer = millis();
      }
      break;

    case 13: {
      float yawErr = 270.0f - sensor.yaw;
      while (yawErr > 180.0f)  yawErr -= 360.0f;
      while (yawErr < -180.0f) yawErr += 360.0f;
      int rot = constrain((int)(-yawErr * 1.8f), -80, 80);
      float bucTarget = (float)params.bucKeepDist;
      float bucErr = bucTarget - sensor.dist[0];
      int vy = constrain((int)(bucErr * 0.4f), -45, 45); 
      int vx = speed; 
      cmdMove(vx, vy, rot);
      if (digitalRead(POLE_CHECK_PIN) == HIGH || sensor.dist[0] < params.stopPoleDist) {
        cmdBrake();
        setRuloSpeed(params.ruloSpeed);
        stateTimer = millis();
        subStep = 14;
      }
      break;
    }

    case 14:
      if (millis() - stateTimer > 5000) {
        setRuloSpeed(0);
        subStep = 15;
        stateTimer = millis();
      }
      break;

    case 15: {
      float yawErr = 270.0f - sensor.yaw;
      while (yawErr > 180.0f)  yawErr -= 360.0f;
      while (yawErr < -180.0f) yawErr += 360.0f;
      int rot = constrain((int)(-yawErr * 1.8f), -80, 80);
      cmdMove(0, -speed, rot); 
      if (sensor.dist[1] < params.stopReceiveDist || io_ext.limit[2]) {
        cmdBrake();
        setRelay(GATE_RELAY, true);
        setRelay(NET_RELAY, true);
        countdownTimer = millis();
        subStep = 16;
      }
      break;
    }

    case 16: {
      unsigned long elapsed = millis() - countdownTimer;
      int timeLeft = params.receiveTimeSec - (elapsed / 1000);
      
      if (xSemaphoreTake(i2cMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
        lcd.setCursor(0, 3);
        snprintf(buf, 21, "Net Close In: %2ds  ", timeLeft > 0 ? timeLeft : 0);
        lcd.print(buf);
        xSemaphoreGive(i2cMutex);
      }
      
      if (elapsed >= (params.receiveTimeSec * 1000)) {
        setRelay(0, false);
        setRelay(1, false);
        comp_reset();
      }
      break;
    }

    default:
      cmdBrake();
      setRuloSpeed(0);
      setRelay(0, false);
      setRelay(1, false);
      comp_reset();
      break;
  }
}

// ============================================================
//  6. CHƯƠNG TRÌNH TEST 2: CHUỖI 19 BƯỚC TỰ HÀNH CHẠY MÙ & CẢM BIẾN
// ============================================================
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

  // Hàm tính toán bù góc xoay MPU9250 mượt mà với Kp = 4.5
  auto getYawCorrection = [&](float refDeg) -> int {
    float err = refDeg - sensor.yaw;
    while (err > 180.0f)  err -= 360.0f;
    while (err < -180.0f) err += 360.0f;
    return constrain((int)(-err * 4.5f), -90, 90);
  };

  switch (test2Step) {
    // ------------------------------------------------------------
    // STEP 1: Đi thẳng theo thời gian -> Dừng lại quay phải 90°
    // ------------------------------------------------------------
    case 1: {
      int spd = test2Steps[0].speed;
      unsigned long durationMs = (unsigned long)(test2Steps[0].timeSec * 1000.0f);

      if (test2SubPhase == 0) {
        stepTimerMs = millis();
        startStepYaw = sensor.yaw;
        test2SubPhase = 1;
      }
      else if (test2SubPhase == 1) { // Đi thẳng giữ góc ban đầu
        if (millis() - stepTimerMs < durationMs) {
          cmdMove(0, spd, getYawCorrection(startStepYaw));
        } else {
          cmdBrake();
          startStepYaw += 90.0f; // Góc đích sau khi xoay phải 90 độ
          test2SubPhase = 2;
        }
      }
      else if (test2SubPhase == 2) { // Dừng tại chỗ quay phải 90 độ
        float err = startStepYaw - sensor.yaw;
        while (err > 180.0f)  err -= 360.0f;
        while (err < -180.0f) err += 360.0f;

        if (abs(err) > 2.0f) {
          cmdMove(0, 0, getYawCorrection(startStepYaw));
        } else {
          cmdBrake();
          test2Step = 2;
          test2SubPhase = 0;
        }
      }
      break;
    }

    // ------------------------------------------------------------
    // STEP 2: Lên dốc trong số giây quy định -> Dừng lại
    // ------------------------------------------------------------
    case 2: {
      int spd = test2Steps[1].speed;
      unsigned long durationMs = (unsigned long)(test2Steps[1].timeSec * 1000.0f);

      if (test2SubPhase == 0) {
        stepTimerMs = millis();
        startStepYaw = sensor.yaw;
        test2SubPhase = 1;
      }
      else if (test2SubPhase == 1) {
        if (millis() - stepTimerMs < durationMs) {
          cmdMove(0, spd, getYawCorrection(startStepYaw));
        } else {
          cmdBrake();
          test2Step = 3;
          test2SubPhase = 0;
        }
      }
      break;
    }

    // ------------------------------------------------------------
    // STEP 3: Chạy ngang sang trái trong số giây quy định -> Dừng lại
    // ------------------------------------------------------------
    case 3: {
      int spd = test2Steps[2].speed;
      unsigned long durationMs = (unsigned long)(test2Steps[2].timeSec * 1000.0f);

      if (test2SubPhase == 0) {
        stepTimerMs = millis();
        startStepYaw = sensor.yaw;
        test2SubPhase = 1;
      }
      else if (test2SubPhase == 1) {
        if (millis() - stepTimerMs < durationMs) {
          cmdMove(-spd, 0, getYawCorrection(startStepYaw));
        } else {
          cmdBrake();
          test2Step = 4;
          test2SubPhase = 0;
        }
      }
      break;
    }

    // ------------------------------------------------------------
    // STEP 4: Chạy chéo tới bên trái -> Giảm tốc <=100mm -> Dừng ở 10mm
    // ------------------------------------------------------------
    case 4: {
      int baseSpd = test2Steps[3].speed;
      if (test2SubPhase == 0) {
        startStepYaw = sensor.yaw;
        test2SubPhase = 1;
      }
      
      int vx = -baseSpd; // Chéo trái
      int vy = baseSpd;  // Tới trước

      if (sensor.dist[2] <= 100) vx = -constrain(baseSpd / 2, 8, baseSpd);
      if (sensor.dist[0] <= 100) vy = constrain(baseSpd / 2, 8, baseSpd);

      if (sensor.dist[2] <= 10) vx = 0;
      if (sensor.dist[0] <= 10) vy = 0;

      cmdMove(vx, vy, getYawCorrection(startStepYaw));

      if (sensor.dist[2] <= 10 && sensor.dist[0] <= 10) {
        cmdBrake();
        test2Step = 5;
        test2SubPhase = 0;
      }
      break;
    }

    // ------------------------------------------------------------
    // STEP 5: Đi sang phải -> Lùi nếu trước < 10mm -> Quay Rulo 5s
    // ------------------------------------------------------------
    case 5: {
      int spd = test2Steps[4].speed;
      unsigned long durationMs = (unsigned long)(test2Steps[4].timeSec * 1000.0f);

      if (test2SubPhase == 0) {
        stepTimerMs = millis();
        startStepYaw = sensor.yaw;
        test2SubPhase = 1;
      }
      else if (test2SubPhase == 1) { // Di chuyển sang phải
        if (millis() - stepTimerMs < durationMs) {
          cmdMove(spd, 0, getYawCorrection(startStepYaw));
        } else {
          cmdBrake();
          test2SubPhase = 2; // Sang kiểm tra khoảng cách trước
        }
      }
      else if (test2SubPhase == 2) { // Kiểm tra khoảng cách trước < 10mm thì lùi chậm
        if (sensor.dist[0] < 10) {
          cmdMove(0, -12, getYawCorrection(startStepYaw)); // Lùi chậm
        } else {
          cmdBrake();
          setRuloSpeed(params.ruloSpeed); // Bật Rulo
          subActionTimerMs = millis();
          test2SubPhase = 3;
        }
      }
      else if (test2SubPhase == 3) { // Đứng im quay Rulo 5s
        cmdMove(0, 0, 0);
        if (millis() - subActionTimerMs >= 5000) {
          setRuloSpeed(0); // Tắt Rulo
          test2Step = 6;
          test2SubPhase = 0;
        }
      }
      break;
    }

    // ------------------------------------------------------------
    // STEP 6: Đi sang phải theo thời gian -> Dừng lại
    // ------------------------------------------------------------
    case 6: {
      int spd = test2Steps[5].speed;
      unsigned long durationMs = (unsigned long)(test2Steps[5].timeSec * 1000.0f);

      if (test2SubPhase == 0) {
        stepTimerMs = millis();
        startStepYaw = sensor.yaw;
        test2SubPhase = 1;
      }
      else if (test2SubPhase == 1) {
        if (millis() - stepTimerMs < durationMs) {
          cmdMove(spd, 0, getYawCorrection(startStepYaw));
        } else {
          cmdBrake();
          test2Step = 7;
          test2SubPhase = 0;
        }
      }
      break;
    }

    // ------------------------------------------------------------
    // STEP 7: Lùi sau -> <=100mm giảm tốc -> Dừng hẳn -> Mở Relay nhận bóng
    // ------------------------------------------------------------
    case 7: {
      int baseSpd = test2Steps[6].speed;
      if (test2SubPhase == 0) {
        startStepYaw = sensor.yaw;
        test2SubPhase = 1;
      }

      int vy = -baseSpd;
      if (sensor.dist[1] <= 100) vy = -constrain(baseSpd / 2, 8, baseSpd);

      if (test2SubPhase == 1) {
        if (sensor.dist[1] <= 10) {
          cmdBrake();
          setRelay(0, true); // Mở Relay nhận bóng
          subActionTimerMs = millis();
          test2SubPhase = 2;
        } else {
          cmdMove(0, vy, getYawCorrection(startStepYaw));
        }
      }
      else if (test2SubPhase == 2) { // Đứng im chờ nhận bóng
        cmdMove(0, 0, 0);
        unsigned long recvMs = (unsigned long)(params.receiveTimeSec * 1000);
        if (millis() - subActionTimerMs >= recvMs) {
          setRelay(0, false); // Đóng Relay
          test2Step = 8;
          test2SubPhase = 0;
        }
      }
      break;
    }

    // ------------------------------------------------------------
    // STEP 8: Đi tới -> <=100mm giảm tốc -> Dừng -> Lùi nếu <10mm -> Quay Rulo 5s
    // ------------------------------------------------------------
    case 8: {
      int baseSpd = test2Steps[7].speed;
      if (test2SubPhase == 0) {
        startStepYaw = sensor.yaw;
        test2SubPhase = 1;
      }

      int vy = baseSpd;
      if (sensor.dist[0] <= 100) vy = constrain(baseSpd / 2, 8, baseSpd);

      if (test2SubPhase == 1) {
        if (sensor.dist[0] <= 10) {
          cmdBrake();
          test2SubPhase = 2;
        } else {
          cmdMove(0, vy, getYawCorrection(startStepYaw));
        }
      }
      else if (test2SubPhase == 2) { // Lùi nếu khoảng cách < 10mm
        if (sensor.dist[0] < 10) {
          cmdMove(0, -12, getYawCorrection(startStepYaw));
        } else {
          cmdBrake();
          setRuloSpeed(params.ruloSpeed);
          subActionTimerMs = millis();
          test2SubPhase = 3;
        }
      }
      else if (test2SubPhase == 3) { // Đứng im quay Rulo 5s
        cmdMove(0, 0, 0);
        if (millis() - subActionTimerMs >= 5000) {
          setRuloSpeed(0);
          test2Step = 9;
          test2SubPhase = 0;
        }
      }
      break;
    }

    // ------------------------------------------------------------
    // STEP 9: Đi sang phải -> Lùi nếu trước < 10mm -> Quay Rulo 5s
    // ------------------------------------------------------------
    case 9: {
      int spd = test2Steps[8].speed;
      unsigned long durationMs = (unsigned long)(test2Steps[8].timeSec * 1000.0f);

      if (test2SubPhase == 0) {
        stepTimerMs = millis();
        startStepYaw = sensor.yaw;
        test2SubPhase = 1;
      }
      else if (test2SubPhase == 1) {
        if (millis() - stepTimerMs < durationMs) {
          cmdMove(spd, 0, getYawCorrection(startStepYaw));
        } else {
          cmdBrake();
          test2SubPhase = 2;
        }
      }
      else if (test2SubPhase == 2) { // Lùi nếu < 10mm
        if (sensor.dist[0] < 10) {
          cmdMove(0, -12, getYawCorrection(startStepYaw));
        } else {
          cmdBrake();
          setRuloSpeed(params.ruloSpeed);
          subActionTimerMs = millis();
          test2SubPhase = 3;
        }
      }
      else if (test2SubPhase == 3) { // Đứng im quay Rulo 5s
        cmdMove(0, 0, 0);
        if (millis() - subActionTimerMs >= 5000) {
          setRuloSpeed(0);
          test2Step = 10;
          test2SubPhase = 0;
        }
      }
      break;
    }

    // ------------------------------------------------------------
    // STEP 10: Lùi về sau theo thời gian quy định -> Dừng lại
    // ------------------------------------------------------------
    case 10: {
      int spd = test2Steps[9].speed;
      unsigned long durationMs = (unsigned long)(test2Steps[9].timeSec * 1000.0f);

      if (test2SubPhase == 0) {
        stepTimerMs = millis();
        startStepYaw = sensor.yaw;
        test2SubPhase = 1;
      }
      else if (test2SubPhase == 1) {
        if (millis() - stepTimerMs < durationMs) {
          cmdMove(0, -spd, getYawCorrection(startStepYaw));
        } else {
          cmdBrake();
          test2Step = 11;
          test2SubPhase = 0;
        }
      }
      break;
    }

    // ------------------------------------------------------------
    // STEP 11: Đi ngang sang phải theo thời gian quy định -> Dừng lại
    // ------------------------------------------------------------
    case 11: {
      int spd = test2Steps[10].speed;
      unsigned long durationMs = (unsigned long)(test2Steps[10].timeSec * 1000.0f);

      if (test2SubPhase == 0) {
        stepTimerMs = millis();
        startStepYaw = sensor.yaw;
        test2SubPhase = 1;
      }
      else if (test2SubPhase == 1) {
        if (millis() - stepTimerMs < durationMs) {
          cmdMove(spd, 0, getYawCorrection(startStepYaw));
        } else {
          cmdBrake();
          test2Step = 12;
          test2SubPhase = 0;
        }
      }
      break;
    }

    // ------------------------------------------------------------
    // STEP 12: Chạy chéo lùi bên phải -> Giảm tốc khi <=100mm -> Dừng ở 10mm -> Sang thẳng Step 14
    // ------------------------------------------------------------
    case 12: {
      int baseSpd = test2Steps[11].speed;
      if (test2SubPhase == 0) {
        startStepYaw = sensor.yaw;
        test2SubPhase = 1;
      }

      int vx = baseSpd;   // Chéo phải
      int vy = -baseSpd;  // Lùi sau

      if (sensor.dist[3] <= 100) vx = constrain(baseSpd / 2, 8, baseSpd);  // Cảm biến phải
      if (sensor.dist[1] <= 100) vy = -constrain(baseSpd / 2, 8, baseSpd); // Cảm biến sau

      if (sensor.dist[3] <= 10) vx = 0;
      if (sensor.dist[1] <= 10) vy = 0;

      cmdMove(vx, vy, getYawCorrection(startStepYaw));

      if (sensor.dist[3] <= 10 && sensor.dist[1] <= 10) {
        cmdBrake();
        test2Step = 14; // Bỏ qua Step 13, chuyển thẳng sang Step 14
        test2SubPhase = 0;
      }
      break;
    }

    // ------------------------------------------------------------
    // STEP 13: BỎ QUA (Chuyển tiếp tự động nếu rơi vào step này)
    // ------------------------------------------------------------
    case 13: {
      test2Step = 14;
      test2SubPhase = 0;
      break;
    }

    // ------------------------------------------------------------
    // STEP 14: Đi sang trái theo thời gian -> Dừng hẳn -> Mở Relay nhận bóng
    // ------------------------------------------------------------
    case 14: {
      int spd = test2Steps[13].speed;
      unsigned long durationMs = (unsigned long)(test2Steps[13].timeSec * 1000.0f);

      if (test2SubPhase == 0) {
        stepTimerMs = millis();
        startStepYaw = sensor.yaw;
        test2SubPhase = 1;
      }
      else if (test2SubPhase == 1) {
        if (millis() - stepTimerMs < durationMs) {
          cmdMove(-spd, 0, getYawCorrection(startStepYaw));
        } else {
          cmdBrake();
          setRelay(0, true); // Mở Relay nhận bóng
          subActionTimerMs = millis();
          test2SubPhase = 2;
        }
      }
      else if (test2SubPhase == 2) { // Đứng im chờ nhận bóng
        cmdMove(0, 0, 0);
        unsigned long recvMs = (unsigned long)(params.receiveTimeSec * 1000);
        if (millis() - subActionTimerMs >= recvMs) {
          setRelay(0, false);
          test2Step = 15;
          test2SubPhase = 0;
        }
      }
      break;
    }

    // ------------------------------------------------------------
    // STEP 15: Đi tới trước -> <=100mm giảm tốc -> Dừng hẳn
    // ------------------------------------------------------------
    case 15: {
      int baseSpd = test2Steps[14].speed;
      if (test2SubPhase == 0) {
        startStepYaw = sensor.yaw;
        test2SubPhase = 1;
      }

      int vy = baseSpd;
      if (sensor.dist[0] <= 100) vy = constrain(baseSpd / 2, 8, baseSpd);

      if (sensor.dist[0] <= 10) {
        cmdBrake();
        test2Step = 16;
        test2SubPhase = 0;
      } else {
        cmdMove(0, vy, getYawCorrection(startStepYaw));
      }
      break;
    }

    // ------------------------------------------------------------
    // STEP 16: Đi sang trái -> Lùi nếu trước < 10mm -> Quay Rulo 5s
    // ------------------------------------------------------------
    case 16: {
      int spd = test2Steps[15].speed;
      unsigned long durationMs = (unsigned long)(test2Steps[15].timeSec * 1000.0f);

      if (test2SubPhase == 0) {
        stepTimerMs = millis();
        startStepYaw = sensor.yaw;
        test2SubPhase = 1;
      }
      else if (test2SubPhase == 1) {
        if (millis() - stepTimerMs < durationMs) {
          cmdMove(-spd, 0, getYawCorrection(startStepYaw));
        } else {
          cmdBrake();
          test2SubPhase = 2;
        }
      }
      else if (test2SubPhase == 2) { // Lùi nếu < 10mm
        if (sensor.dist[0] < 10) {
          cmdMove(0, -12, getYawCorrection(startStepYaw));
        } else {
          cmdBrake();
          setRuloSpeed(params.ruloSpeed);
          subActionTimerMs = millis();
          test2SubPhase = 3;
        }
      }
      else if (test2SubPhase == 3) { // Đứng im quay Rulo 5s
        cmdMove(0, 0, 0);
        if (millis() - subActionTimerMs >= 5000) {
          setRuloSpeed(0);
          test2Step = 17;
          test2SubPhase = 0;
        }
      }
      break;
    }

    // ------------------------------------------------------------
    // STEP 17: Đi sang phải -> Lùi nếu trước < 10mm -> Quay Rulo 5s
    // ------------------------------------------------------------
    case 17: {
      int spd = test2Steps[16].speed;
      unsigned long durationMs = (unsigned long)(test2Steps[16].timeSec * 1000.0f);

      if (test2SubPhase == 0) {
        stepTimerMs = millis();
        startStepYaw = sensor.yaw;
        test2SubPhase = 1;
      }
      else if (test2SubPhase == 1) {
        if (millis() - stepTimerMs < durationMs) {
          cmdMove(spd, 0, getYawCorrection(startStepYaw));
        } else {
          cmdBrake();
          test2SubPhase = 2;
        }
      }
      else if (test2SubPhase == 2) { // Lùi nếu < 10mm
        if (sensor.dist[0] < 10) {
          cmdMove(0, -12, getYawCorrection(startStepYaw));
        } else {
          cmdBrake();
          setRuloSpeed(params.ruloSpeed);
          subActionTimerMs = millis();
          test2SubPhase = 3;
        }
      }
      else if (test2SubPhase == 3) { // Đứng im quay Rulo 5s
        cmdMove(0, 0, 0);
        if (millis() - subActionTimerMs >= 5000) {
          setRuloSpeed(0);
          test2Step = 18;
          test2SubPhase = 0;
        }
      }
      break;
    }

    // ------------------------------------------------------------
    // STEP 18: Đi sang phải -> Lùi nếu trước < 10mm -> Quay Rulo 5s
    // ------------------------------------------------------------
    case 18: {
      int spd = test2Steps[17].speed;
      unsigned long durationMs = (unsigned long)(test2Steps[17].timeSec * 1000.0f);

      if (test2SubPhase == 0) {
        stepTimerMs = millis();
        startStepYaw = sensor.yaw;
        test2SubPhase = 1;
      }
      else if (test2SubPhase == 1) {
        if (millis() - stepTimerMs < durationMs) {
          cmdMove(spd, 0, getYawCorrection(startStepYaw));
        } else {
          cmdBrake();
          test2SubPhase = 2;
        }
      }
      else if (test2SubPhase == 2) { // Lùi nếu < 10mm
        if (sensor.dist[0] < 10) {
          cmdMove(0, -12, getYawCorrection(startStepYaw));
        } else {
          cmdBrake();
          setRuloSpeed(params.ruloSpeed);
          subActionTimerMs = millis();
          test2SubPhase = 3;
        }
      }
      else if (test2SubPhase == 3) { // Đứng im quay Rulo 5s
        cmdMove(0, 0, 0);
        if (millis() - subActionTimerMs >= 5000) {
          setRuloSpeed(0);
          test2Step = 19;
          test2SubPhase = 0;
        }
      }
      break;
    }

    // ------------------------------------------------------------
    // STEP 19: Lùi về sau theo thời gian -> Kết thúc chương trình
    // ------------------------------------------------------------
    case 19: {
      int spd = test2Steps[18].speed;
      unsigned long durationMs = (unsigned long)(test2Steps[18].timeSec * 1000.0f);

      if (test2SubPhase == 0) {
        stepTimerMs = millis();
        startStepYaw = sensor.yaw;
        test2SubPhase = 1;
      }
      else if (test2SubPhase == 1) {
        if (millis() - stepTimerMs < durationMs) {
          cmdMove(0, -spd, getYawCorrection(startStepYaw));
        } else {
          cmdBrake();
          Serial.println("[TEST 2] Hoan thanh 19 Step Tinh tien & Cam bien!");
          comp_reset();
        }
      }
      break;
    }
  }
}

// ============================================================
//  OTHER TEST & DEMO PROGRAMS
// ============================================================
static float circleTheta1 = 0.0f;
void runProgram_CircleConstantHeading() {
  circleTheta1 += 0.03f; 
  int speed = constrain(params.baseSpeed, 0, params.maxSpeed);
  int vx = (int)(speed * cos(circleTheta1));
  int vy = (int)(speed * sin(circleTheta1));
  float yawErr = 0.0f - sensor.yaw;
  while (yawErr > 180.0f)  yawErr -= 360.0f;
  while (yawErr < -180.0f) yawErr += 360.0f;
  int w = constrain((int)(-yawErr * 1.5f), -60, 60);
  cmdMove(vx, vy, w);
}

static float circleTheta2 = 0.0f;
static float targetSpinYaw = 0.0f;
void runProgram_CircleWithSpin() {
  circleTheta2 += 0.03f; 
  if (circleTheta2 >= 2.0f * PI) circleTheta2 -= 2.0f * PI;
  int speed = constrain(params.baseSpeed, 0, params.maxSpeed);
  float vx_world = (float)speed * cos(circleTheta2);
  float vy_world = (float)speed * sin(circleTheta2);
  targetSpinYaw += 6.5f; 
  if (targetSpinYaw >= 360.0f) targetSpinYaw -= 360.0f;
  float yawErr = targetSpinYaw - sensor.yaw;
  while (yawErr > 180.0f)  yawErr -= 360.0f;
  while (yawErr < -180.0f) yawErr += 360.0f;
  int w = constrain((int)(-yawErr * 2.2f), -130, 130);
  float yaw_rad = sensor.yaw * DEG_TO_RAD;
  int vx_robot = (int)(vx_world * cos(yaw_rad) + vy_world * sin(yaw_rad));
  int vy_robot = (int)(-vx_world * sin(yaw_rad) + vy_world * cos(yaw_rad));
  cmdMove(vx_robot, vy_robot, w);
}

static float targetSpinYaw8 = 0.0f;
static bool initStep8 = false;

void runProgram_Traj30cm45deg() {
  if (!comp_isActive()) { initStep8 = false; return; }
  if (subStep == 0 && !initStep8) { stateTimer = millis(); targetSpinYaw8 = sensor.yaw; initStep8 = true; }
  int speed = constrain(params.baseSpeed, 0, params.maxSpeed);
  targetSpinYaw8 += 6.5f; 
  if (targetSpinYaw8 >= 360.0f) targetSpinYaw8 -= 360.0f;
  float yawErr = targetSpinYaw8 - sensor.yaw;
  while (yawErr > 180.0f)  yawErr -= 360.0f;
  while (yawErr < -180.0f) yawErr += 360.0f;
  int w = constrain((int)(-yawErr * 2.2f), -130, 130);
  float vx_world = 0.0f, vy_world = 0.0f;

  switch (subStep) {
    case 0: vy_world = (float)speed; if (millis() - stateTimer > 1500) { stateTimer = millis(); subStep = 1; } break;
    case 1: vy_world = -(float)speed; if (millis() - stateTimer > 1500) { stateTimer = millis(); subStep = 2; } break;
    case 2: vx_world = -(float)speed; if (millis() - stateTimer > 1500) { stateTimer = millis(); subStep = 3; } break;
    case 3: vx_world = (float)speed; if (millis() - stateTimer > 1500) { cmdBrake(); initStep8 = false; comp_reset(); return; } break;
    default: cmdBrake(); initStep8 = false; comp_reset(); return; 
  }

  float yaw_rad = sensor.yaw * DEG_TO_RAD;
  int vx_robot = (int)(vx_world * cos(yaw_rad) + vy_world * sin(yaw_rad));
  int vy_robot = (int)(-vx_world * sin(yaw_rad) + vy_world * cos(yaw_rad));
  cmdMove(vx_robot, vy_robot, w);
}

void runProgram_TestMotor() {
  switch (subStep) {
    case 0:
      movePreciseRotations(3.0f, 0.0f, 0.0f, 0.0f);
      subStep = 1;
      stateTimer = millis();
      break;

    case 1:
      if (!preciseMoveActive && (millis() - stateTimer > 300)) {
        movePreciseRotations(0.0f, 3.0f, 0.0f, 0.0f);
        subStep = 2;
        stateTimer = millis();
      }
      break;

    case 2:
      if (!preciseMoveActive && (millis() - stateTimer > 300)) {
        movePreciseRotations(0.0f, 0.0f, 3.0f, 0.0f);
        subStep = 3;
        stateTimer = millis();
      }
      break;

    case 3:
      if (!preciseMoveActive && (millis() - stateTimer > 300)) {
        movePreciseRotations(0.0f, 0.0f, 0.0f, 3.0f);
        subStep = 4;
        stateTimer = millis();
      }
      break;

    case 4:
      if (!preciseMoveActive && (millis() - stateTimer > 300)) {
        comp_reset();
      }
      break;

    default:
      cmdBrake();
      comp_reset();
      break;
  }
}

void runProgram_TestRulo() {
  setRuloSpeed(ruloTestSpeed);
}

void runProgram_TestRelay() {
}

void runProgram_Test3() {
  cmdBrake();
}

// ============================================================
//  14. CHƯƠNG TRÌNH TEST SERVO TỰ ĐỘNG (SERVO 180° & 360°)
// ============================================================
static bool testServoInit = false;
static int  lastAngle180  = -1;
static int  lastAngle360  = -1;

void runProgram_TestServo() {
  if (!comp_isActive()) {
    testServoInit = false;
    lastAngle180  = -1;
    lastAngle360  = -1;
    return;
  }

  if (!testServoInit) {
    stateTimer    = millis();
    testServoInit = true;
    lastAngle180  = -1;
    lastAngle360  = -1;
    subStep       = 0;
    Serial.println("[TEST_SERVO] Continuous Test Active: Servo 180 toggling 0 <-> 90 deg, Servo 360 spinning continuously.");
  }

  // 1. Servo 360° quay tiến liên tục max tốc độ (mức 180)
  if (lastAngle360 != 180) {
    lastAngle360 = 180;
    setServo(1, 180);
  }

  // 2. Servo 180° tự động đảo góc 0° <-> 90° liên tục mỗi 1.0 giây (1000ms)
  unsigned long elapsed = millis() - stateTimer;
  int target180 = ((elapsed / 1000) % 2 == 0) ? 90 : 0;

  if (lastAngle180 != target180) {
    lastAngle180 = target180;
    setServo(0, target180);
  }
}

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
    case 8:  runProgram_CircleWithSpin();       break; 
    case 9:  runProgram_Traj30cm45deg();        break; 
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