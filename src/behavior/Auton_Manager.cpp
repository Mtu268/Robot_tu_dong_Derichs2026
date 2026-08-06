#include "behavior/Auton_Manager.h"
#include "config/global_sync.h"

CompRuntime comp;

const char* assignableNames[TOTAL_ASSIGNABLE] = {
  "1.Chuong trinh chuan",     
  "2.Danh nhanh thang nhanh", 
  "3.Khoi dong lai",          
  "4.Chon diem den",          
  "5.Test 1",                 
  "6.Test 2",                 
  "7.Test 3",                 
  "8.Circle Constant",        
  "9.Circle Spin",            
  "10.Traj 30cm 45deg",       
  "11.Test Motor",            
  "12.Test Rulo",             
  "13.Test Relay",
  "14.Test Servo"             
};

int subStep = 0;
unsigned long stateTimer = 0;
float ramped_vx = 0.0f;
float ramped_vy = 0.0f;
float ramped_w  = 0.0f;
bool relayTestState = false;

int selectedKho = 0; 
bool selectedPoles[6] = {false, false, false, false, false, false};
int  targetPoleCursor = 0; 

// Khai báo biến lưu vết tốc độ Rulo hiện tại
static int currentRuloSpeed = -999;

void setRuloSpeed(int speed) {
  speed = constrain(speed, -255, 255);
  if (speed == currentRuloSpeed) return; 
  currentRuloSpeed = speed;

  // Gửi giá trị PWM trực tiếp xuống Arduino Mega mà không qua hàm map() trung gian
  sendToMega("$RULO," + String(speed));
  Serial.printf("[HAL_PERIPH] Rulo Speed set to direct PWM: %d\n", speed);
}

float getParamByIndex(int idx) {
  switch (idx) {
    case 0: return params.kp;
    case 1: return params.ki;
    case 2: return params.kd;
    case 3: return params.lineKp;
    case 4: return params.lineKd;
    case 5: return (float)params.baseSpeed;
    case 6: return (float)params.maxSpeed;
    case 7: return (float)params.obstacleThresh;
    case 8: return (float)params.whiteCalib;
    case 9: return (float)params.blackCalib;
    case 10: return (float)params.stopPoleDist;
    case 11: return (float)params.stopReceiveDist;
    case 12: return (float)params.bucKeepDist;
    case 13: return (float)params.receiveTimeSec;
    case 14: return (float)params.ruloSpeed;
    case 15: return (float)params.straightTimeSec;
    default: return 0.0f;
  }
}

void setParamByIndex(int idx, float val) {
  switch (idx) {
    case 0: params.kp = val; break;
    case 1: params.ki = val; break;
    case 2: params.kd = val; break;
    case 3: params.lineKp = val; break;
    case 4: params.lineKd = val; break;
    case 5: params.baseSpeed = constrain((int)val, 0, 255); break;
    case 6: params.maxSpeed = constrain((int)val, 0, 255); break;
    case 7: params.obstacleThresh = (uint16_t)constrain((int)val, 50, 3000); break;
    case 8: 
      params.whiteCalib = constrain((int)val, 0, 1023);
      params.lineThresh = (params.whiteCalib + params.blackCalib) / 2;
      sendToMega("$SET_LINE,0,0," + String(params.lineThresh));
      break;
    case 9: 
      params.blackCalib = constrain((int)val, 0, 1023);
      params.lineThresh = (params.whiteCalib + params.blackCalib) / 2;
      sendToMega("$SET_LINE,0,0," + String(params.lineThresh));
      break;
    case 10: params.stopPoleDist = (uint16_t)constrain((int)val, 20, 1000); break;
    case 11: params.stopReceiveDist = (uint16_t)constrain((int)val, 20, 1000); break;
    case 12: params.bucKeepDist = (uint16_t)constrain((int)val, 20, 1000); break;
    case 13: params.receiveTimeSec = (uint16_t)constrain((int)val, 1, 60); break;
    case 14: params.ruloSpeed = constrain((int)val, -255, 255); break;
    case 15: params.straightTimeSec = (uint16_t)constrain((int)val, 1, 60); break;
  }
  pendingSaveParams = true;
  Serial.printf("[PARAM_SYNC] Updated Param [%d] = %.2f (Calculated lineThresh = %d)\n", idx, val, params.lineThresh);
}

void parseUsbSerialCommand(String cmd) {
  cmd.trim();
  if (cmd.length() == 0) return;

  Serial.printf("[USB_RX] Command received: %s\n", cmd.c_str());

  if (cmd == "$START") {
    resetIMUToZero();
    if (primedTarget < 0) primedTarget = 0;
    comp_prime_global(1, primedTarget);
    comp.state = COMP_RUNNING;
    comp.stateStartMs = millis();
    subStep = 0;
    robotRunning = true;
    currentMode = MODE_AUTO;
  }
  else if (cmd == "$PAUSE") {
    currentRuloSpeed = -999;
    comp_pause();
  }
  else if (cmd == "$STOP") {
    currentRuloSpeed = -999;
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
  else if (cmd.startsWith("$KHO,")) {
    selectedKho = cmd.substring(5).toInt();
    Serial.printf("[CMD] Selected Warehouse: Kho %s\n", selectedKho == 0 ? "A" : "B");
  }
  else if (cmd.startsWith("$POLE_TOGGLE,")) {
    int comma = cmd.indexOf(',', 13);
    if (comma != -1) {
      int pNum = cmd.substring(13, comma).toInt();
      int pState = cmd.substring(comma + 1).toInt();
      if (pNum >= 1 && pNum <= 6) {
        selectedPoles[pNum - 1] = (pState == 1);
        Serial.printf("[CMD] Pole T%d set to %s\n", pNum, pState ? "ON" : "OFF");
      }
    }
  }
  else if (cmd.startsWith("$RULO,")) {
    int spd = cmd.substring(6).toInt();
    ruloTestSpeed = spd;
    setRuloSpeed(spd);
  }
  else if (cmd.startsWith("$RELAY,")) {
    int comma = cmd.indexOf(',', 7);
    if (comma != -1) {
      int rIdx = cmd.substring(7, comma).toInt();
      int rState = cmd.substring(comma + 1).toInt();
      setRelay(rIdx, rState == 1);
    }
  }
  else if (cmd.startsWith("$BTN,")) {
    String btn = cmd.substring(5);
    if (btn == "ENC_LEFT") {
      portENTER_CRITICAL(&encoderMux);
      menuDelta--;
      portEXIT_CRITICAL(&encoderMux);
    } else if (btn == "ENC_RIGHT") {
      portENTER_CRITICAL(&encoderMux);
      menuDelta++;
      portEXIT_CRITICAL(&encoderMux);
    } else if (btn == "SEL") {
      menuShortPressFlag = true;
    } else if (btn == "BACK") {
      menuLongPressFlag = true;
    }
  }
  else if (cmd.startsWith("$GOAL,")) {
    String goalNode = cmd.substring(6);
    Serial.printf("[CMD] Target Goal Node set to: %s\n", goalNode.c_str());
  }
  else if (cmd.startsWith("$PARAM,")) {
    int comma = cmd.indexOf(',', 7);
    if (comma != -1) {
      int pIdx = cmd.substring(7, comma).toInt();
      float pVal = cmd.substring(comma + 1).toFloat();
      setParamByIndex(pIdx, pVal);
    }
  }
  else if (cmd.startsWith("$MOVE,")) {
    int c1 = cmd.indexOf(',');
    int c2 = cmd.indexOf(',', c1 + 1);
    int c3 = cmd.indexOf(',', c2 + 1);
    if (c1 != -1 && c2 != -1 && c3 != -1) {
      int vx = cmd.substring(c1 + 1, c2).toInt();
      int vy = cmd.substring(c2 + 1, c3).toInt();
      int w  = cmd.substring(c3 + 1).toInt();
      cmdMove(vx, vy, w);
    }
  }
}

void cmdMoveRamped(int target_vx, int target_vy, int target_w) {
  float accel_rate = 6.0f;  
  float decel_rate = 18.0f; 
  
  if (abs(target_vx) > abs(ramped_vx)) {
    if (target_vx > ramped_vx) ramped_vx = min((float)target_vx, ramped_vx + accel_rate);
    else ramped_vx = max((float)target_vx, ramped_vx - accel_rate);
  } else {
    if (target_vx > ramped_vx) ramped_vx = min((float)target_vx, ramped_vx + decel_rate);
    else ramped_vx = max((float)target_vx, ramped_vx - decel_rate);
  }

  if (abs(target_vy) > abs(ramped_vy)) {
    if (target_vy > ramped_vy) ramped_vy = min((float)target_vy, ramped_vy + accel_rate);
    else ramped_vy = max((float)target_vy, ramped_vy - accel_rate);
  } else {
    if (target_vy > ramped_vy) ramped_vy = min((float)target_vy, ramped_vy + decel_rate);
    else ramped_vy = max((float)target_vy, ramped_vy - decel_rate);
  }

  if (abs(target_w) > abs(ramped_w)) {
    if (target_w > ramped_w) ramped_w = min((float)target_w, ramped_w + accel_rate);
    else ramped_w = max((float)target_w, ramped_w - accel_rate);
  } else {
    if (target_w > ramped_w) ramped_w = min((float)target_w, ramped_w + decel_rate);
    else ramped_w = max((float)target_w, ramped_w - decel_rate);
  }

  cmdMove((int)ramped_vx, (int)ramped_vy, (int)ramped_w);
}

bool auton_handleInput(int delta, bool sel, bool bk) {
  if (comp.state != COMP_RUNNING) return false;

  if (primedTarget == 11) {
    if (delta != 0) {
      ruloTestSpeed = constrain(ruloTestSpeed + delta, -255, 255);
      setRuloSpeed(ruloTestSpeed); 
    }
    if (sel || bk) {
      setRuloSpeed(0); 
      comp_reset();
    }
    return true;
  }

  if (primedTarget == 12) {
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
      if (pcf_btnC1) { 
        currentPressedBtn = 1; primedTarget = btnC1_target;
        comp.state = COMP_PRIMED; comp.stateStartMs = millis(); pcf_btnC1 = false; 
        menuState = MENU_COMP; 
      }
      else if (pcf_btnC2) { 
        currentPressedBtn = 2; primedTarget = btnC2_target;
        comp.state = COMP_PRIMED; comp.stateStartMs = millis(); pcf_btnC2 = false; 
        menuState = MENU_COMP;
      }
      else if (pcf_btnC3) { 
        currentPressedBtn = 3; primedTarget = btnC3_target;
        comp.state = COMP_PRIMED; comp.stateStartMs = millis(); pcf_btnC3 = false; 
        menuState = MENU_COMP;
      }
      else if (pcf_btnC4) { 
        currentPressedBtn = 4; primedTarget = btnC4_target;
        comp.state = COMP_PRIMED; comp.stateStartMs = millis(); pcf_btnC4 = false; 
        menuState = MENU_COMP;
      }
      break;

    case COMP_PRIMED:
      if (pcf_btnC1) { currentPressedBtn = 1; primedTarget = btnC1_target; comp.stateStartMs = millis(); pcf_btnC1 = false; }
      else if (pcf_btnC2) { currentPressedBtn = 2; primedTarget = btnC2_target; comp.stateStartMs = millis(); pcf_btnC2 = false; }
      else if (pcf_btnC3) { currentPressedBtn = 3; primedTarget = btnC3_target; comp.stateStartMs = millis(); pcf_btnC3 = false; }
      else if (pcf_btnC4) { currentPressedBtn = 4; primedTarget = btnC4_target; comp.stateStartMs = millis(); pcf_btnC4 = false; }
      else if (pcf_btnStart) {
        resetIMUToZero(); 
        comp.state = COMP_RUNNING;
        comp.stateStartMs = millis();
        subStep = 0;
        robotRunning = true;
        currentMode = MODE_AUTO;
        ramped_vx = 0.0f; ramped_vy = 0.0f; ramped_w  = 0.0f;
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

    default:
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
void comp_pause() { cmdBrake(); currentRuloSpeed = -999; setRuloSpeed(0); }
void comp_resume() { comp.state = COMP_RUNNING; }

void comp_reset() {
  cmdBrake();
  currentRuloSpeed = -999;
  setRuloSpeed(0);
  setServo(0, 0);   // Servo 180° trả về góc 0°
  setServo(1, 90);  // Servo 360° dừng quay hoàn toàn (mức 90)
  setRelay(0, false);
  setRelay(1, false);
  for (int i = 2; i < 16; i++) setRelay(i, false);
  relayTestState = false;
  robotRunning = false;
  currentMode = MODE_IDLE;
  comp.state = COMP_IDLE;
  primedTarget = -1;
  currentPressedBtn = 0;
  subStep = 0;
  pcf_btnStart = false; pcf_btnStop = false;
  pcf_btnC1 = false; pcf_btnC2 = false; pcf_btnC3 = false; pcf_btnC4 = false;
  ramped_vx = 0.0f; ramped_vy = 0.0f; ramped_w = 0.0f;
  menuState = MENU_MAIN; 
}

bool comp_isActive() { return (comp.state != COMP_IDLE); }

void comp_updateLCD() {
  char buf[21];
  if (comp.state == COMP_IDLE) {
    return;
  }
  else if (comp.state == COMP_PRIMED) {
    if (primedTarget == 2) { 
      lcdLine(0, "=== KHOI DONG LAI ===");
      snprintf(buf, 21, "Btn C%d -> Ready!", currentPressedBtn); lcdLine(1, buf);
      snprintf(buf, 21, "Kho: <%s>", selectedKho == 0 ? " Kho A (Tren) " : " Kho B (Duoi) ");
      lcdLine(2, buf);
      lcdLine(3, "Press [START] to Run");
    } 
    else if (primedTarget == 3) { 
      lcdLine(0, "=== CHON TRU (1-6) ===");
      snprintf(buf, 21, "T1:%s T2:%s T3:%s", 
        selectedPoles[0] ? "[*]" : "[.]", 
        selectedPoles[1] ? "[*]" : "[.]", 
        selectedPoles[2] ? "[*]" : "[.]");
      lcdLine(1, buf);

      snprintf(buf, 21, "T4:%s T5:%s T6:%s", 
        selectedPoles[3] ? "[*]" : "[.]", 
        selectedPoles[4] ? "[*]" : "[.]", 
        selectedPoles[5] ? "[*]" : "[.]");
      lcdLine(2, buf);

      snprintf(buf, 21, ">Tru %d: %s [START]", 
        targetPoleCursor + 1, 
        selectedPoles[targetPoleCursor] ? "BAT " : "TAT ");
      lcdLine(3, buf);
    }
    else {
      lcdLine(0, "=== PROGRAM READY ===");
      snprintf(buf, 21, "Btn C%d -> Ready!", currentPressedBtn); lcdLine(1, buf);
      snprintf(buf, 21, "Run: %s", formatLcdLine(assignableNames[primedTarget], true, 15).c_str()); lcdLine(2, buf);
      lcdLine(3, "Press [START] to Run");
    }
  }
  else if (comp.state == COMP_RUNNING) {
    if (primedTarget == 11) {
      lcdLine(0, "=== TEST MOTOR RULO ===");
      snprintf(buf, 21, "Speed PWM: %4d     ", ruloTestSpeed); lcdLine(1, buf);
      lcdLine(2, "Xoay num = Doi toc do");
      lcdLine(3, "Nhan [SEL/BK] = Thoat");
    } 
    else if (primedTarget == 12) {
      lcdLine(0, "=== TEST RELAY KHI ===");
      snprintf(buf, 21, "Relay 0&1: %s     ", relayTestState ? "ON (DONG)" : "OFF (MO) "); lcdLine(1, buf);
      lcdLine(2, "Nhan [SEL] = Bat/Tat");
      lcdLine(3, "Nhan giu [BK] = Thoat");
    }
    else {
      lcdLine(0, "=== ACTIVE RUN ===");
      snprintf(buf, 21, "C%d:%s", currentPressedBtn, formatLcdLine(assignableNames[primedTarget], true, 16).c_str()); lcdLine(1, buf);
      snprintf(buf, 21, "Step: %d | Time: %ds", subStep, (millis() - comp.stateStartMs)/1000); lcdLine(2, buf);
      snprintf(buf, 21, "Y:%5.1f P:%4.1f R:%4.1f", sensor.yaw, sensor.pitch, sensor.roll); lcdLine(3, buf);
    }
  }
  else if (comp.state == COMP_STOPPING) {
    lcdLine(0, "=== SAFE STOP ===");
    lcdLine(1, "Stopping robot...");
    lcdLine(2, "Please wait...");
  }
}