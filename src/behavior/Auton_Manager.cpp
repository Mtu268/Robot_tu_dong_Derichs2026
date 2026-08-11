#include "behavior/Auton_Manager.h"
#include "behavior/Auton_Strategies.h"
#include "config/global_sync.h"
#include "hal/Peripheral_Bridge.h"
#include "hal/IO_Expander.h"
#include "ui/LCD_Menu.h"

extern int testMotorActiveWheel; // Import biến trạng thái từ Auton_Strategies.cpp

CompRuntime comp;

const char* assignableNames[TOTAL_ASSIGNABLE] = {
  "1.Chuong trinh chuan",     // 0
  "2.Danh nhanh thang nhanh", // 1
  "3.Khoi dong lai",          // 2
  "4.Chon diem den",          // 3
  "5.Test 1",                 // 4
  "6.Test 2",                 // 5
  "7.Test 3",                 // 6
  "8.Circle Constant",        // 7
  "9.Test Bo Bong",           // 8
  "10.Test Nhan Bong",        // 9
  "11.Test Motor",            // 10
  "12.Test Rulo",             // 11
  "13.Test Relay",            // 12
  "14.Test Servo"             // 13
};

int subStep = 0;
unsigned long stateTimer = 0;
float ramped_vx = 0.0f;
float ramped_vy = 0.0f;
float ramped_w  = 0.0f;
bool relayTestState = false;

void parseUsbSerialCommand(String cmd) {
  cmd.trim();
  if (cmd.length() == 0) return;

  if (cmd == "$START") {
    resetIMUToZero();
    if (primedTarget < 0) primedTarget = 0;
    comp_prime_global(1, primedTarget);
    comp.state = COMP_RUNNING;
    comp.stateStartMs = millis();
    subStep = 0;
    robotRunning = true;
    currentMode = MODE_AUTO;
    auton_resetDispenseState();
    auton_resetReceiveState();
  }
  else if (cmd == "$PAUSE") {
    comp_pause();
  }
  else if (cmd == "$STOP") {
    comp_reset();
    cmdStop();
    robotRunning = false;
    currentMode = MODE_IDLE;
  }
  else if (cmd.startsWith("$AUTON_SELECT,")) {
    int idx = cmd.substring(14).toInt();
    idx = constrain(idx, 0, TOTAL_ASSIGNABLE - 1);
    primedTarget = idx;
    comp_prime_global(1, idx);
  }
  else if (cmd.startsWith("$RULO,")) {
    int spd = cmd.substring(6).toInt();
    params.ruloSpeed = spd;
    ruloTestSpeed = spd;
    setRuloSpeed(spd);
  }
}

bool auton_handleInput(int delta, bool sel, bool bk) {
  if (comp.state != COMP_RUNNING) return false;

  if (primedTarget == 11) { // Test Rulo
    if (delta != 0) {
      params.ruloSpeed = constrain(params.ruloSpeed + delta, -255, 255);
      ruloTestSpeed = params.ruloSpeed;
      setRuloSpeed(params.ruloSpeed); 
    }
    if (sel || bk) {
      setRuloSpeed(0); 
      pendingSaveParams = true;
      comp_reset();
    }
    return true;
  }

  if (primedTarget == 12) { // Test Relay
    if (sel) {
      relayTestState = !relayTestState;
      setRelay(0, relayTestState);
      setRelay(1, relayTestState);
    }
    if (bk) {
      setRelay(0, false);
      setRelay(1, false);
      relayTestState = false;
      comp_reset();
    }
    return true;
  }

  if (bk) {
    comp_reset();
    return true;
  }

  return false;
}

void comp_update() {
  if (pcf_btnStop && comp.state != COMP_IDLE) {
    comp.state = COMP_STOPPING;
    comp.stateStartMs = millis();
    cmdStop();
    setRuloSpeed(0);
    setRelay(0, false);
    setRelay(1, false);
    relayTestState = false;
    return;
  }

  switch (comp.state) {
    case COMP_IDLE:
      if (pcf_btnC1) { currentPressedBtn = 1; primedTarget = btnC1_target; comp.state = COMP_PRIMED; comp.stateStartMs = millis(); pcf_btnC1 = false; menuState = MENU_COMP; }
      else if (pcf_btnC2) { currentPressedBtn = 2; primedTarget = btnC2_target; comp.state = COMP_PRIMED; comp.stateStartMs = millis(); pcf_btnC2 = false; menuState = MENU_COMP; }
      else if (pcf_btnC3) { currentPressedBtn = 3; primedTarget = btnC3_target; comp.state = COMP_PRIMED; comp.stateStartMs = millis(); pcf_btnC3 = false; menuState = MENU_COMP; }
      else if (pcf_btnC4) { currentPressedBtn = 4; primedTarget = btnC4_target; comp.state = COMP_PRIMED; comp.stateStartMs = millis(); pcf_btnC4 = false; menuState = MENU_COMP; }
      break;

    case COMP_PRIMED:
      if (pcf_btnStart) {
        resetIMUToZero(); 
        comp.state = COMP_RUNNING;
        comp.stateStartMs = millis();
        subStep = 0;
        robotRunning = true;
        currentMode = MODE_AUTO;
        ramped_vx = 0.0f; ramped_vy = 0.0f; ramped_w = 0.0f;
        auton_resetDispenseState();
        auton_resetReceiveState();
        pcf_btnStart = false; 
      }
      break;

    case COMP_RUNNING:
      executeAutonTask(); 
      break;

    case COMP_STOPPING:
      if (millis() - comp.stateStartMs >= 1000) {
        comp_reset();
      }
      break;
  }
}

void comp_prime_global(int button, int target) {
  currentPressedBtn = button;
  primedTarget = target;
  comp.state = COMP_PRIMED;
  comp.stateStartMs = millis();
  menuState = MENU_COMP; 
}

void comp_start() {}
void comp_pause() { cmdBrake(); setRuloSpeed(0); }
void comp_resume() { comp.state = COMP_RUNNING; }

void comp_reset() {
  cmdBrake();
  setRuloSpeed(0);
  setServo(0, 0);   
  setServo(1, 90);  
  setRelay(0, false);
  setRelay(1, false);
  auton_resetDispenseState();
  auton_resetReceiveState();
  robotRunning = false;
  currentMode = MODE_IDLE;
  comp.state = COMP_IDLE;
  primedTarget = -1;
  currentPressedBtn = 0;
  subStep = 0;
  menuState = MENU_MAIN; 
}

bool comp_isActive() { return (comp.state != COMP_IDLE); }

void comp_updateLCD() {
  char buf[21];
  if (comp.state == COMP_IDLE) return;

  if (comp.state == COMP_PRIMED) {
    lcdLine(0, "=== PROGRAM READY ===");
    snprintf(buf, 21, "Btn C%d -> Ready!", currentPressedBtn); lcdLine(1, buf);
    snprintf(buf, 21, "Run: %s", formatLcdLine(assignableNames[primedTarget], true, 15).c_str()); lcdLine(2, buf);
    lcdLine(3, "Press [START] to Run");
  }
  else if (comp.state == COMP_RUNNING) {
    if (primedTarget == 10) { // Test Motor - Hien thi quay don le tung banh
      lcdLine(0, "=TEST MOTOR (SINGLE)=");
      switch (testMotorActiveWheel) {
        case 1:
          lcdLine(1, "BANH 1: FL (Truoc-T)");
          snprintf(buf, 21, "Enc FL: %6d", sensor.enc[0]); lcdLine(2, buf);
          break;
        case 2:
          lcdLine(1, "BANH 2: FR (Truoc-P)");
          snprintf(buf, 21, "Enc FR: %6d", sensor.enc[1]); lcdLine(2, buf);
          break;
        case 3:
          lcdLine(1, "BANH 3: RL (Sau-T)");
          snprintf(buf, 21, "Enc RL: %6d", sensor.enc[2]); lcdLine(2, buf);
          break;
        case 4:
          lcdLine(1, "BANH 4: RR (Sau-P)");
          snprintf(buf, 21, "Enc RR: %6d", sensor.enc[3]); lcdLine(2, buf);
          break;
        default:
          lcdLine(1, "Dung / Chuyen Banh..");
          lcdLine(2, "Xung Enc -> Check");
          break;
      }
      lcdLine(3, "Hold [BK] to Exit");
    } else {
      lcdLine(0, "=== ACTIVE RUN ===");
      snprintf(buf, 21, "C%d:%s", currentPressedBtn, formatLcdLine(assignableNames[primedTarget], true, 16).c_str()); lcdLine(1, buf);
      snprintf(buf, 21, "Step: %d | Time: %ds", subStep, (int)((millis() - comp.stateStartMs)/1000)); lcdLine(2, buf);
      snprintf(buf, 21, "Y:%5.1f P:%4.1f R:%4.1f", sensor.yaw, sensor.pitch, sensor.roll); lcdLine(3, buf);
    }
  }
}