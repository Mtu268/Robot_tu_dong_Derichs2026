#include "ui/LCD_Menu.h"
#include "config/global_sync.h"
#include "behavior/Auto_PID_Tune.h"
#include "behavior/Auton_Manager.h"
#include "NavMap.h"

#define LCD_COLS         20
#define VISIBLE_ROWS      3
#define MONITOR_PAGES     5
#define STATUS_PAGES      3

const char* mainMenuItems[] = {
  "1.Tu dong",
  "2.Xem thong so",
  "3.Dieu chinh param",
  "4.Calibration",
  "5.Status",
  "6.Auto PID Calib",
  "7.Robot thi dau",
  "8.Dung robot",
  "9.Kiem tra Nut & IO"
};
const int MAIN_MENU_COUNT = 9;

const char* autoMenuItems[] = {
  "Do line",
  "Tranh vat can",
  "Do line + Tranh VC",
  "DUNG robot"
};
const int AUTO_MENU_COUNT = 4;

const char* calibMenuItems[] = {
  "1. Calib Line Auto", 
  "2. Calib MPU Zero",
  "3. Xem du lieu calib",
  "4. Luu Vi Tri Pole", 
  "5. Luu Vi Tri Box",  
  "6. Luu Vi Tri Buc"   
};
const int CALIB_MENU_COUNT = 6;

const ParamDef paramDefs[] = {
  {"KP Motor",        0}, // 0
  {"KI Motor",        0}, // 1
  {"KD Motor",        0}, // 2
  {"KP Line",         0}, // 3
  {"KD Line",         0}, // 4
  {"Base Speed",      1}, // 5
  {"Max Speed",       1}, // 6
  {"Obs Thresh mm",   1}, // 7
  {"White Calib",     1}, // 8
  {"Black Calib",     1}, // 9
  {"Stop Pole mm",    1}, // 10
  {"Stop Recv mm",    1}, // 11
  {"Keep Buc mm",     1}, // 12
  {"Recv Time sec",   1}, // 13
  {"Rulo Speed",      1}, // 14
  {"Straight Time s", 1}, // 15
  {"Thong so Test 2", 1}  // 16: Menu vào điều chỉnh 19 Step Test 2
};
const int PARAM_MENU_COUNT = 17;

static int menuIndex      = 0;
static int subIndex       = 0;
static int editIndex      = 0;
static int assignSubIndex = 0; 
static int monitorPage    = 0;
static int statusPage     = 0;

static int test2StepSelected = 0; // Step đang chọn (0 -> 18)
static int test2FieldEdit    = 0; // 0: Toc do, 1: Thoi gian

static float* getParamFloatPtr(int idx) {
  switch(idx){
    case 0: return &params.kp;
    case 1: return &params.ki;
    case 2: return &params.kd;
    case 3: return &params.lineKp;
    case 4: return &params.lineKd;
    default: return nullptr;
  }
}

static int getParamInt(int idx) {
  switch(idx){
    case 5: return params.baseSpeed;
    case 6: return params.maxSpeed;
    case 7: return (int)params.obstacleThresh;
    case 8: return params.whiteCalib;
    case 9: return params.blackCalib;
    case 10: return (int)params.stopPoleDist;
    case 11: return (int)params.stopReceiveDist;
    case 12: return (int)params.bucKeepDist;
    case 13: return (int)params.receiveTimeSec;
    case 14: return params.ruloSpeed;
    case 15: return (int)params.straightTimeSec;
    default: return 0;
  }
}

static void setParamInt(int idx, int v) {
  switch(idx){
    case 5: params.baseSpeed      = constrain(v, 0, 255); break;
    case 6: params.maxSpeed       = constrain(v, 0, 255); break;
    case 7: params.obstacleThresh = (uint16_t)constrain(v, 50, 5000); break;
    case 8: 
      params.whiteCalib = constrain(v, 0, 1023);
      params.lineThresh = (params.whiteCalib + params.blackCalib) / 2;
      sendToMega("$SET_LINE,0,0," + String(params.lineThresh));
      break;
    case 9: 
      params.blackCalib = constrain(v, 0, 1023);
      params.lineThresh = (params.whiteCalib + params.blackCalib) / 2;
      sendToMega("$SET_LINE,0,0," + String(params.lineThresh));
      break;
    case 10: params.stopPoleDist    = (uint16_t)constrain(v, 20, 1000); break;
    case 11: params.stopReceiveDist = (uint16_t)constrain(v, 20, 1000); break;
    case 12: params.bucKeepDist     = (uint16_t)constrain(v, 20, 1000); break;
    case 13: params.receiveTimeSec  = (uint16_t)constrain(v, 1, 60); break;
    case 14: params.ruloSpeed       = constrain(v, -255, 255); break; // Dải PWM trực tiếp -255..255
    case 15: params.straightTimeSec = (uint16_t)constrain(v, 1, 60); break;
  }
}

String getLineStr(uint16_t lineVal) {
  String s = "";
  for (int i = 7; i >= 0; i--) {
    s += ((lineVal >> i) & 1) ? "1" : "0";
  }
  return s;
}

static String get4BitBinGroupStr(uint8_t byteVal) {
  String s = "";
  for (int i = 7; i >= 0; i--) {
    s += ((byteVal >> i) & 1) ? "1" : "0";
    if (i == 4) s += " ";
  }
  return s;
}

String formatLcdLine(String itemText, bool isSelected, int maxWidth) {
  if (!isSelected) {
    if ((int)itemText.length() > maxWidth) {
      return itemText.substring(0, maxWidth);
    }
    return itemText;
  }
  
  int totalLen = itemText.length();
  if (totalLen <= maxWidth) {
    return itemText;
  }
  
  int cycle = totalLen + 4; 
  int tick = (millis() / 350) % (cycle + 3); 
  int offset = 0;
  if (tick > 3) {
    offset = tick - 3;
  }
  
  String padStr = itemText + "    "; 
  String scrolled = "";
  int len = padStr.length();
  for (int i = 0; i < maxWidth; i++) {
    scrolled += padStr[(offset + i) % len];
  }
  return scrolled;
}

void lcdLine(int row, String s) {
  while((int)s.length() < 20) {
    s += " ";
  }
  lcd.setCursor(0, row);
  lcd.print(s.substring(0, 20));
}

void displayListMenu(const char** items, int count, int selected, const char* title) {
  int scroll = (selected >= VISIBLE_ROWS) ? selected - VISIBLE_ROWS + 1 : 0;
  lcdLine(0, String(title));
  for(int r = 0; r < VISIBLE_ROWS; r++) {
    int i = r + scroll;
    if(i < count) {
      bool isSel = (i == selected);
      String s = isSel ? ">" : " "; 
      s += formatLcdLine(String(items[i]), isSel, 19); 
      lcdLine(r + 1, s);
    } else {
      lcdLine(r + 1, "");
    }
  }
}

void handleMenuInput(int delta) {
  bool up  = (delta < 0);
  bool dn  = (delta > 0);
  bool sel = btnShortPress;
  bool bk  = btnLongPress;

  if (comp.state == COMP_RUNNING) {
    if (auton_handleInput(delta, sel, bk)) {
      return;
    }
  }

  if (delta == 0 && !sel && !bk) return;

  switch(menuState) {
    case MENU_MAIN:
      if(up) menuIndex   = (menuIndex - 1 + MAIN_MENU_COUNT) % MAIN_MENU_COUNT;
      if(dn) menuIndex   = (menuIndex + 1) % MAIN_MENU_COUNT;
      if(sel) {
        if(menuIndex == 0) { currentMode = MODE_AUTO; menuState = MENU_AUTO; }
        else if(menuIndex == 1) menuState = MENU_MONITOR;
        else if(menuIndex == 2) menuState = MENU_PARAMS;
        else if(menuIndex == 3) menuState = MENU_CALIB;
        else if(menuIndex == 4) menuState = MENU_STATUS;
        else if(menuIndex == 5) { calib_begin(); menuState = MENU_AUTO_CALIB; } 
        else if(menuIndex == 6) { activeCompProgram = 0; menuState = MENU_COMP; } 
        else if(menuIndex == 7) { cmdStop(); robotRunning = false; currentMode = MODE_IDLE; } 
        else if(menuIndex == 8) { menuState = MENU_TEST_IO; }
      }
      break;

    case MENU_TEST_IO:
      if (sel || bk) {
        menuState = MENU_MAIN;
      }
      break;

    case MENU_AUTO:
      if(up) subIndex = (subIndex - 1 + 4) % 4;
      if(dn) subIndex = (subIndex + 1) % 4;
      if(sel) {
        if(subIndex < 3) {
          resetIMUToZero();
          autoProgram = subIndex;
          robotRunning = true;
          menuState = MENU_AUTO_RUNNING;
        } else {
          cmdStop();
          robotRunning = false;
          currentMode = MODE_IDLE;
          menuState = MENU_MAIN;
        }
      }
      if(bk) { currentMode = MODE_IDLE; menuState = MENU_MAIN; }
      break;

    case MENU_AUTO_RUNNING:
      if(sel || bk) {
        cmdStop();
        robotRunning = false;
        currentMode = MODE_IDLE;
        menuState = MENU_MAIN;
      }
      break;

    case MENU_MONITOR:
      if(bk) { menuState = MENU_MAIN; break; }
      if(dn) monitorPage = (monitorPage + 1) % MONITOR_PAGES;
      if(up) monitorPage = (monitorPage - 1 + MONITOR_PAGES) % MONITOR_PAGES;
      break;

    case MENU_STATUS:
      if(bk) { menuState = MENU_MAIN; break; }
      if(dn) statusPage = (statusPage + 1) % STATUS_PAGES;
      if(up) statusPage = (statusPage - 1 + STATUS_PAGES) % STATUS_PAGES;
      break;

    case MENU_PARAMS:
      if(bk) { menuState = MENU_MAIN; break; }
      if(up) subIndex = (subIndex - 1 + PARAM_MENU_COUNT) % PARAM_MENU_COUNT;
      if(dn) subIndex = (subIndex + 1) % PARAM_MENU_COUNT;
      if(sel){ 
        if (subIndex == 16) {
          test2StepSelected = 0;
          menuState = MENU_TEST2_STEPS;
        } else {
          editIndex = subIndex; 
          menuState = MENU_PARAMS_EDIT; 
        }
      }
      break;

    case MENU_TEST2_STEPS:
      if(bk) { menuState = MENU_PARAMS; break; }
      if(up) test2StepSelected = (test2StepSelected - 1 + 19) % 19;
      if(dn) test2StepSelected = (test2StepSelected + 1) % 19;
      if(sel) {
        test2FieldEdit = 0;
        menuState = MENU_TEST2_EDIT_STEP;
      }
      break;

    case MENU_TEST2_EDIT_STEP:
      if(bk) { menuState = MENU_TEST2_STEPS; break; }
      if(up || dn) {
        if (test2FieldEdit == 0) { // Đang chỉnh tốc độ
          int spd = test2Steps[test2StepSelected].speed;
          if (up) spd += 5;
          if (dn) spd -= 5;
          test2Steps[test2StepSelected].speed = constrain(spd, 0, 255);
        } else { // Đang chỉnh thời gian
          float t = test2Steps[test2StepSelected].timeSec;
          if (up) t += 0.5f;
          if (dn) t -= 0.5f;
          test2Steps[test2StepSelected].timeSec = constrain(t, 0.1f, 60.0f);
        }
      }
      if(sel) {
        test2FieldEdit = (test2FieldEdit + 1) % 2;
        pendingSaveParams = true;
      }
      break;

    case MENU_PARAMS_EDIT:
      if(bk) { menuState = MENU_PARAMS; break; }
      if(up || dn) {
        if (editIndex < 5) {
          float step = 0.05f;
          float *fVal = getParamFloatPtr(editIndex);
          if (up) *fVal += step;
          if (dn) *fVal -= step;
          *fVal = constrain(*fVal, 0.0f, 99.0f);
        } else {
          int step = (editIndex >= 7 && editIndex <= 9) ? 10 : 1;
          if (editIndex == 10 || editIndex == 11 || editIndex == 12) step = 5;
          if (editIndex == 14) step = 10; // Tăng giảm PWM theo nấc 10
          int iVal = getParamInt(editIndex);
          if (up) iVal += step;
          if (dn) iVal -= step;
          setParamInt(editIndex, iVal);
        }
      }
      if(sel){
        pendingSaveParams = true; 
        menuState = MENU_PARAMS;
      }
      break;

    case MENU_CALIB:
      if(bk) { menuState = MENU_MAIN; break; }
      if(up) subIndex = (subIndex - 1 + CALIB_MENU_COUNT) % CALIB_MENU_COUNT;
      if(dn) subIndex = (subIndex + 1) % CALIB_MENU_COUNT;
      if(sel){
        editIndex = subIndex; 
        menuState = MENU_CALIB_RUN;
        if (editIndex == 0) {
          calibLineStep = CALIB_STEP_NONE; 
        }
      }
      break;

    case MENU_CALIB_RUN:
      if(bk) { 
        menuState = MENU_CALIB; 
        calibLineStep = CALIB_STEP_NONE;
        break; 
      }
      
      if (editIndex == 0) { 
        if (sel) {
          if (calibLineStep == CALIB_STEP_NONE) {
            sendToMega("$CAL_WHITE"); 
            calibLineStep = CALIB_STEP_WAIT_WHITE;
          }
          else if (calibLineStep == CALIB_STEP_SHOW_WHITE) {
            calibLineStep = CALIB_STEP_PROMPT_BLACK;
          }
          else if (calibLineStep == CALIB_STEP_PROMPT_BLACK) {
            sendToMega("$CAL_BLACK"); 
            calibLineStep = CALIB_STEP_WAIT_BLACK;
          }
          else if (calibLineStep == CALIB_STEP_SHOW_BLACK) {
            int optimal = (calibWhiteAvg + params.blackCalib) / 2; 
            params.lineThresh = optimal;
            saveParams(); 
            calibLineStep = CALIB_STEP_DONE;
          }
          else if (calibLineStep == CALIB_STEP_DONE) {
            menuState = MENU_CALIB;
            calibLineStep = CALIB_STEP_NONE;
          }
        }
      } 
      else if (editIndex == 1) { 
        if (sel) {
          params.yawOffset   += sensor.yaw; 
          params.rollOffset  += sensor.roll;
          params.pitchOffset += sensor.pitch;
          saveParams(); 
          menuState = MENU_CALIB;
        }
      } 
      else if (editIndex == 2) { 
        if (sel) menuState = MENU_CALIB;
      }
      else if (editIndex == 3) {
        if (sel) {
          params.stopPoleDist = sensor.dist[0]; 
          saveParams();
          menuState = MENU_CALIB;
        }
      }
      else if (editIndex == 4) {
        if (sel) {
          params.stopReceiveDist = sensor.dist[1]; 
          saveParams();
          menuState = MENU_CALIB;
        }
      }
      else if (editIndex == 5) {
        if (sel) {
          params.bucKeepDist = sensor.dist[0]; 
          saveParams();
          menuState = MENU_CALIB;
        }
      }
      break;

    case MENU_AUTO_CALIB:
      calib_handleBtn(delta, btnShortPress, btnLongPress);
      if(!calib_isActive()) menuState = MENU_MAIN; 
      break;

    case MENU_COMP:
      if (comp_isActive()) {
        if (comp.state == COMP_PRIMED) {
          if (primedTarget == 2) {
            if (delta != 0) {
              selectedKho = (selectedKho == 0) ? 1 : 0;
            }
          }
          else if (primedTarget == 3) {
            if (delta != 0) {
              targetPoleCursor = (targetPoleCursor + delta + 6) % 6;
            }
            if (sel) {
              selectedPoles[targetPoleCursor] = !selectedPoles[targetPoleCursor];
              return; 
            }
          }
        }

        if (bk) {
          comp_reset();
          menuState = MENU_MAIN;
        }
      } else {
        if(up) activeCompProgram = (activeCompProgram - 1 + 4) % 4; 
        if(dn) activeCompProgram = (activeCompProgram + 1) % 4;
        if(sel) {
          if (activeCompProgram == 0)      assignSubIndex = btnC1_target;
          else if (activeCompProgram == 1) assignSubIndex = btnC2_target;
          else if (activeCompProgram == 2) assignSubIndex = btnC3_target;
          else if (activeCompProgram == 3) assignSubIndex = btnC4_target;

          menuState = MENU_COMP_ASSIGN;
        }
        if(bk) {
          comp_reset();
          menuState = MENU_MAIN;
        }
      }
      break;

    case MENU_COMP_ASSIGN:
      if(up) assignSubIndex = (assignSubIndex - 1 + TOTAL_ASSIGNABLE) % TOTAL_ASSIGNABLE;
      if(dn) assignSubIndex = (assignSubIndex + 1) % TOTAL_ASSIGNABLE;
      if(sel) {
        if (activeCompProgram == 0)      btnC1_target = assignSubIndex;
        else if (activeCompProgram == 1) btnC2_target = assignSubIndex;
        else if (activeCompProgram == 2) btnC3_target = assignSubIndex;
        else if (activeCompProgram == 3) btnC4_target = assignSubIndex;

        pendingSaveParams = true; 
        menuState = MENU_COMP;    
      }
      if(bk) {
        menuState = MENU_COMP; 
      }
      break;
  }
}

void updateLCD() {
  if(xSemaphoreTake(i2cMutex, pdMS_TO_TICKS(10)) != pdTRUE) return;
  char buf[21];

  switch(menuState){
    case MENU_MAIN:
      displayListMenu(mainMenuItems, MAIN_MENU_COUNT, menuIndex, "=== NQ MECANUM ===");
      break;

    case MENU_TEST_IO: {
      snprintf(buf, 21, "P1_RAW: %s", get4BitBinGroupStr(io_ext.rawPCF1).c_str());
      lcdLine(0, buf);
      
      snprintf(buf, 21, "P2_RAW: %s", get4BitBinGroupStr(io_ext.rawPCF2).c_str());
      lcdLine(1, buf);

      snprintf(buf, 21, "P1_ACT: %s", get4BitBinGroupStr((uint8_t)(~io_ext.rawPCF1)).c_str());
      lcdLine(2, buf);

      snprintf(buf, 21, "P2_ACT: %s", get4BitBinGroupStr((uint8_t)(~io_ext.rawPCF2)).c_str());
      lcdLine(3, buf);
      break;
    }

    case MENU_AUTO:
      displayListMenu(autoMenuItems, AUTO_MENU_COUNT, subIndex, "--- TU DONG ---");
      break;

    case MENU_AUTO_RUNNING:
      lcdLine(0, ">> AUTO P"+String(autoProgram+1)+" [SEL=STOP]");
      snprintf(buf,21,"F:%4dmm  B:%4dmm", sensor.dist[0],sensor.dist[1]); lcdLine(1,buf);
      snprintf(buf,21,"L:%4dmm  R:%4dmm", sensor.dist[2],sensor.dist[3]); lcdLine(2,buf);
      snprintf(buf,21,"Yaw:%7.1f deg  ", sensor.yaw);                     lcdLine(3,buf);
      break;

    case MENU_MONITOR:
      switch(monitorPage){
        case 0:
          lcdLine(0,"=MPU= [xoay=trang]");
          snprintf(buf,21,"R:%5.1f  P:%5.1f deg", sensor.roll, sensor.pitch); lcdLine(1,buf);
          snprintf(buf,21,"Raw Yaw: %6.1f deg", cf_yaw);                      lcdLine(2,buf);
          snprintf(buf,21,"Rel Yaw: %6.1f deg", sensor.yaw);                  lcdLine(3,buf);
          break;
        case 1:
          lcdLine(0,"=DISTANCE(mm)= p2/5");
          snprintf(buf,21,"Front: %5d      ", sensor.dist[0]); lcdLine(1,buf);
          snprintf(buf,21,"Back : %5d      ", sensor.dist[1]); lcdLine(2,buf);
          snprintf(buf,21,"L:%5d  R:%5d ", sensor.dist[2],sensor.dist[3]); lcdLine(3,buf);
          break;
        case 2:
          snprintf(buf,21,"FRONT: %s", getLineStr(sensor.line[0]).c_str()); lcdLine(0,buf);
          snprintf(buf,21,"BACK : %s", getLineStr(sensor.line[1]).c_str()); lcdLine(1,buf);
          snprintf(buf,21,"LEFT : %s", getLineStr(sensor.line[2]).c_str()); lcdLine(2,buf);
          snprintf(buf,21,"RIGHT: %s", getLineStr(sensor.line[3]).c_str()); lcdLine(3,buf);
          break;
        case 3:
          lcdLine(0,"=ENCODER RAW= p4/5");
          snprintf(buf,21,"W1:%7ld W2:%7ld",(long)sensor.enc[0],(long)sensor.enc[1]); lcdLine(1,buf);
          snprintf(buf,21,"W3:%7ld W4:%7ld",(long)sensor.enc[2],(long)sensor.enc[3]); lcdLine(2,buf);
          lcdLine(3,"Xoay num de chuyen");
          break;
        case 4:
          lcdLine(0,"=MOTOR SPEED= p5/5");
          snprintf(buf,21,"W1:%5.1f  W2:%5.1f", sensor.speed[0], sensor.speed[1]); lcdLine(1,buf);
          snprintf(buf,21,"W3:%5.1f  W4:%5.1f", sensor.speed[2], sensor.speed[3]); lcdLine(2,buf); 
          lcdLine(3,"(RPM tren ESP32)");
          break;
      }
      break;

    case MENU_STATUS: {
      switch (statusPage) {
        case 0:
          lcdLine(0, "=== STATUS 1/3 ===");
          lcdLine(1, "ESP32 Brain : ONLINE");
          snprintf(buf, 21, "TCA9548A Div: %s", health.tcaOK ? "OK" : "ERROR"); lcdLine(2, buf);
          snprintf(buf, 21, "Mega Slave  : %s", health.megaOK ? "OK" : "TIMEOUT"); lcdLine(3, buf);
          break;
          
        case 1:
          lcdLine(0, "=== STATUS 2/3 ===");
          snprintf(buf, 21, "MPU9250 IMU : %s", health.mpuOK ? "OK" : "ERROR"); lcdLine(1, buf);
          snprintf(buf, 21, "VL53 F:%s  B:%s", 
            health.vl53OK[0] ? "OK " : "ERR", 
            health.vl53OK[1] ? "OK " : "ERR"); lcdLine(2, buf);
          snprintf(buf, 21, "VL53 L:%s  R:%s", 
            health.vl53OK[2] ? "OK " : "ERR", 
            health.vl53OK[3] ? "OK " : "ERR"); lcdLine(3, buf);
          break;
          
        case 2:
          lcdLine(0, "=== STATUS 3/3 ===");
          snprintf(buf, 21, "Line Sensor : %s", health.lineOK ? "OK" : "TIMEOUT"); lcdLine(1, buf);
          snprintf(buf, 21, "Encoders    : %s", health.encOK ? "OK" : "TIMEOUT"); lcdLine(2, buf);
          lcdLine(3, "Xoay num de chuyen");
          break;
      }
      break;
    }

    case MENU_PARAMS: {
      int scroll = (subIndex >= VISIBLE_ROWS) ? subIndex - VISIBLE_ROWS + 1 : 0;
      lcdLine(0, "===== PARAMS =====");
      for(int r = 0; r < VISIBLE_ROWS; r++) {
        int i = r + scroll;
        if(i < PARAM_MENU_COUNT) {
          bool isSel = (i == subIndex);
          char cursorChar = isSel ? '>' : ' ';
          String nameStr = String(paramDefs[i].name);
          
          char valBuf[10];
          float* fp = getParamFloatPtr(i);
          if(fp) {
            dtostrf(*fp, 6, 3, valBuf); 
          } else if (i == 16) {
            snprintf(valBuf, sizeof(valBuf), "[19 Step]");
          } else {
            snprintf(valBuf, sizeof(valBuf), "%d", getParamInt(i));
          }
          String valStr = String(valBuf);
          valStr.trim();
          
          int nameWidth = 20 - 1 - 1 - valStr.length();
          String scrolledName = formatLcdLine(nameStr, isSel, nameWidth);
          
          snprintf(buf, 21, "%c%s:%s", cursorChar, scrolledName.c_str(), valStr.c_str());
          lcdLine(r + 1, buf);
        } else {
          lcdLine(r + 1, "");
        }
      }
      break;
    }

    case MENU_TEST2_STEPS: {
      int scroll = (test2StepSelected >= VISIBLE_ROWS) ? test2StepSelected - VISIBLE_ROWS + 1 : 0;
      lcdLine(0, "== DIEU CHINH TEST 2 ==");
      for(int r = 0; r < VISIBLE_ROWS; r++) {
        int i = r + scroll;
        if(i < 19) {
          bool isSel = (i == test2StepSelected);
          snprintf(buf, 21, "%cStep %02d: Spd%3d %4.1fs", 
                   isSel ? '>' : ' ', 
                   i + 1, 
                   test2Steps[i].speed, 
                   test2Steps[i].timeSec);
          lcdLine(r + 1, buf);
        } else {
          lcdLine(r + 1, "");
        }
      }
      break;
    }

    case MENU_TEST2_EDIT_STEP: {
      snprintf(buf, 21, ">> CHINH STEP %02d <<", test2StepSelected + 1);
      lcdLine(0, buf);
      snprintf(buf, 21, "%c Toc do   : %3d PWM", (test2FieldEdit == 0) ? '>' : ' ', test2Steps[test2StepSelected].speed);
      lcdLine(1, buf);
      snprintf(buf, 21, "%c Thoi gian: %4.1f s  ", (test2FieldEdit == 1) ? '>' : ' ', test2Steps[test2StepSelected].timeSec);
      lcdLine(2, buf);
      lcdLine(3, "SEL=Doi truong BK=Thoat");
      break;
    }

    case MENU_PARAMS_EDIT: {
      lcdLine(0, ">> DIEU CHINH:");
      snprintf(buf, 21, " %-19s", paramDefs[editIndex].name); lcdLine(1, buf);
      float* fp = getParamFloatPtr(editIndex);
      if(fp) snprintf(buf, 21, " Gia tri:%9.3f  ", *fp);
      else   snprintf(buf, 21, " Gia tri:%9d   ", getParamInt(editIndex));
      lcdLine(2, buf);
      lcdLine(3, " Xoay=doi  SEL=luu");
      break;
    }

    case MENU_CALIB:
      displayListMenu(calibMenuItems, CALIB_MENU_COUNT, subIndex, "=== CALIBRATION ==");
      break;

    case MENU_CALIB_RUN:
      lcdLine(0, "=== CALIBRATION ===");
      if (editIndex == 0) { 
        switch(calibLineStep) {
          case CALIB_STEP_NONE:
            lcdLine(1, "Dat len NÊN TRẮNG");
            lcdLine(2, "Nhan SEL de do");
            lcdLine(3, "[BACK] de thoat");
            break;
          case CALIB_STEP_WAIT_WHITE:
            lcdLine(1, "Dang do mau...");
            lcdLine(2, "Nen TRANG thuc te");
            lcdLine(3, "Vui long cho!");
            break;
          case CALIB_STEP_SHOW_WHITE:
            snprintf(buf, 21, "Trang Avg: %d", calibWhiteAvg);
            lcdLine(1, buf);
            lcdLine(2, "Dat len VẠCH ĐEN");
            lcdLine(3, "Nhan SEL de tiep");
            break;
          case CALIB_STEP_PROMPT_BLACK:
            lcdLine(1, "Dat len VẠCH ĐEN");
            lcdLine(2, "Nhan SEL de do");
            lcdLine(3, "[BACK] de thoat");
            break;
          case CALIB_STEP_WAIT_BLACK:
            lcdLine(1, "Dang do mau...");
            lcdLine(2, "Vach DEN thuc te");
            lcdLine(3, "Vui long cho!");
            break;
          case CALIB_STEP_SHOW_BLACK:
            snprintf(buf, 21, "Den Avg: %d", params.blackCalib); 
            lcdLine(1, buf);
            lcdLine(2, "Nhan SEL de tinh");
            lcdLine(3, "nguong toi uu");
            break;
          case CALIB_STEP_DONE: {
            int optimal = params.lineThresh;
            snprintf(buf, 21, "Nguong luu: %d", optimal);
            lcdLine(1, buf);
            lcdLine(2, "Da dong bo Mega!");
            lcdLine(3, "Nhan SEL de thoat");
            break;
          }
        }
      }
      else if (editIndex == 1) { 
        snprintf(buf, 21, " YawOff=%.2f OK!   ", params.yawOffset);
        lcdLine(1, buf);
        lcdLine(2, " MPU da reset zero ");
        lcdLine(3, " [Nhan de thoat]   ");
      }
      else if (editIndex == 2) { 
        snprintf(buf, 21, " YawOff: %8.2f  ", params.yawOffset);        lcdLine(1, buf);
        snprintf(buf, 21, " LineThr:%8d  ", params.lineThresh);          lcdLine(2, buf);
        snprintf(buf, 21, " ObsThr: %8d  ", (int)params.obstacleThresh); lcdLine(3, buf);
      }
      else if (editIndex == 3) {
        lcdLine(1, "Dat robot truoc Pole");
        snprintf(buf, 21, "Sensor F: %4d mm  ", sensor.dist[0]);
        lcdLine(2, buf);
        lcdLine(3, "Nhan [SEL] de luu   ");
      }
      else if (editIndex == 4) {
        lcdLine(1, "Dat lui vao o xanh  ");
        snprintf(buf, 21, "Sensor B: %4d mm  ", sensor.dist[1]);
        lcdLine(2, buf);
        lcdLine(3, "Nhan [SEL] de luu   ");
      }
      else if (editIndex == 5) {
        lcdLine(1, "Dat bam sat buc go  ");
        snprintf(buf, 21, "Sensor F: %4d mm  ", sensor.dist[0]);
        lcdLine(2, buf);
        lcdLine(3, "Nhan [SEL] de luu   ");
      }
      break;

    case MENU_AUTO_CALIB:
      calib_updateLCD(); 
      break;

    case MENU_COMP: {
      if (comp_isActive()) {
        comp_updateLCD(); 
      } else {
        String compButtonLabels[4] = {
          "C1:" + String(assignableNames[btnC1_target]),
          "C2:" + String(assignableNames[btnC2_target]),
          "C3:" + String(assignableNames[btnC3_target]),
          "C4:" + String(assignableNames[btnC4_target])
        };
        
        int scroll = (activeCompProgram >= VISIBLE_ROWS) ? activeCompProgram - VISIBLE_ROWS + 1 : 0;
        lcdLine(0, "=== PHIM TAT C1-C4 ===");
        for(int r = 0; r < VISIBLE_ROWS; r++) {
          int i = r + scroll;
          if(i < 4) {
            bool isSel = (i == activeCompProgram);
            String s = isSel ? ">" : " "; 
            s += formatLcdLine(compButtonLabels[i], isSel, 19); 
            lcdLine(r + 1, s);
          } else {
            lcdLine(r + 1, "");
          }
        }
      }
      break;
    }

    case MENU_COMP_ASSIGN: {
      snprintf(buf, 21, "=== GAN CHO NUT C%d ===", activeCompProgram + 1);
      displayListMenu(assignableNames, TOTAL_ASSIGNABLE, assignSubIndex, buf);
      break;
    }
  }
  xSemaphoreGive(i2cMutex);
}

void MenuTask(void* pv) {
  while(true) {
    int delta = 0;
    portENTER_CRITICAL(&encoderMux);
    delta = menuDelta; menuDelta = 0;
    portEXIT_CRITICAL(&encoderMux);

    btnShortPress = menuShortPressFlag; menuShortPressFlag = false;
    btnLongPress  = menuLongPressFlag;  menuLongPressFlag  = false;

    handleMenuInput(delta);

    if (pendingSaveParams) {
      pendingSaveParams = false;
      saveParams();
    }
    vTaskDelay(pdMS_TO_TICKS(20));
  }
}

void LCDTask(void* pv) {
  while(true) {
    updateLCD();
    vTaskDelay(pdMS_TO_TICKS(100));
  }
}