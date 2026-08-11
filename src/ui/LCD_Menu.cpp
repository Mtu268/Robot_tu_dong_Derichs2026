#include "ui/LCD_Menu.h"
#include "config/global_sync.h"
#include "behavior/Auton_Manager.h"

#define VISIBLE_ROWS      3
#define MONITOR_PAGES     4
#define TEST_IO_PAGES     3

const char* mainMenuItems[] = {
  "1.Xem thong so",
  "2.Dieu chinh param",
  "3.Robot thi dau",
  "4.Kiem tra Nut & IO"
};
const int MAIN_MENU_COUNT = 4;

const ParamDef paramDefs[] = {
  {"KP Motor",        0}, 
  {"KI Motor",        0}, 
  {"KD Motor",        0}, 
  {"KP Line",         0}, 
  {"KD Line",         0}, 
  {"Base Speed",      1}, 
  {"Max Speed",       1}, 
  {"Obs Thresh mm",   1}, 
  {"Stop Pole mm",    1}, 
  {"Stop Recv mm",    1}, 
  {"Keep Buc mm",     1}, 
  {"Recv Time sec",   1}, 
  {"Rulo Speed",      1}, 
  {"Straight Time s", 1}, 
  {"Target Ball Count",1},
  {"ToF Offset mm",   1},
  {"Buoc Chuan (18)", 1},
  {"Buoc Test 2 (19)",1}, 
  {"Buoc Test 3 (10)",1}
};
const int PARAM_MENU_COUNT = 19;

static int menuIndex      = 0;
static int subIndex       = 0;
static int editIndex      = 0;
static int assignSubIndex = 0; 
static int monitorPage    = 0;
static int testIoPage     = 0;

static int selectedStepIdx = 0;
static int editStepField   = 0; // 0: Speed, 1: TimeSec

static String formatDist(uint16_t val) {
  if (val == 9991) return " E1 ";
  if (val == 9992) return " E2 ";
  if (val == 9993) return " E3 ";
  if (val == 9994) return " E4 ";
  if (val == 9999) return "9999";
  char b[6];
  snprintf(b, sizeof(b), "%4d", val);
  return String(b);
}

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
    case 8: return (int)params.stopPoleDist;
    case 9: return (int)params.stopReceiveDist;
    case 10: return (int)params.bucKeepDist;
    case 11: return (int)params.receiveTimeSec;
    case 12: return params.ruloSpeed;
    case 13: return (int)params.straightTimeSec;
    case 14: return (int)params.targetBallCount;
    case 15: return (int)params.tofOffset;
    default: return 0;
  }
}

static void setParamInt(int idx, int v) {
  switch(idx){
    case 5: params.baseSpeed      = constrain(v, 0, 255); break;
    case 6: params.maxSpeed       = constrain(v, 0, 255); break;
    case 7: params.obstacleThresh = (uint16_t)constrain(v, 50, 5000); break;
    case 8: params.stopPoleDist   = (uint16_t)constrain(v, 20, 1000); break;
    case 9: params.stopReceiveDist= (uint16_t)constrain(v, 20, 1000); break;
    case 10: params.bucKeepDist   = (uint16_t)constrain(v, 20, 1000); break;
    case 11: params.receiveTimeSec= (uint16_t)constrain(v, 1, 60); break;
    case 12: params.ruloSpeed     = constrain(v, -255, 255); break;
    case 13: params.straightTimeSec= (uint16_t)constrain(v, 1, 60); break;
    case 14: params.targetBallCount= (uint16_t)constrain(v, 1, 50); break;
    case 15: params.tofOffset     = (uint16_t)constrain(v, 0, 500); break;
  }
}

String formatLcdLine(String itemText, bool isSelected, int maxWidth) {
  if (!isSelected) {
    if ((int)itemText.length() > maxWidth) return itemText.substring(0, maxWidth);
    return itemText;
  }
  int totalLen = itemText.length();
  if (totalLen <= maxWidth) return itemText;
  
  int cycle = totalLen + 4; 
  int tick = (millis() / 350) % (cycle + 3); 
  int offset = (tick > 3) ? tick - 3 : 0;
  
  String padStr = itemText + "    "; 
  String scrolled = "";
  int len = padStr.length();
  for (int i = 0; i < maxWidth; i++) {
    scrolled += padStr[(offset + i) % len];
  }
  return scrolled;
}

void lcdLine(int row, String s) {
  while((int)s.length() < 20) s += " ";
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
    if (auton_handleInput(delta, sel, bk)) return;
  }

  if (delta == 0 && !sel && !bk) return;

  switch(menuState) {
    case MENU_MAIN:
      if(up) menuIndex = (menuIndex - 1 + MAIN_MENU_COUNT) % MAIN_MENU_COUNT;
      if(dn) menuIndex = (menuIndex + 1) % MAIN_MENU_COUNT;
      if(sel) {
        if(menuIndex == 0)      menuState = MENU_MONITOR;
        else if(menuIndex == 1) menuState = MENU_PARAMS;
        else if(menuIndex == 2) { activeCompProgram = 0; menuState = MENU_COMP; } 
        else if(menuIndex == 3) { testIoPage = 0; menuState = MENU_TEST_IO; }
      }
      break;

    case MENU_TEST_IO:
      if (bk) { menuState = MENU_MAIN; break; }
      if (dn) testIoPage = (testIoPage + 1) % TEST_IO_PAGES;
      if (up) testIoPage = (testIoPage - 1 + TEST_IO_PAGES) % TEST_IO_PAGES;
      if (sel) { if (testIoPage == 2) resetDispensedBallCount(); }
      break;

    case MENU_MONITOR:
      if (bk) { menuState = MENU_MAIN; break; }
      if (dn) monitorPage = (monitorPage + 1) % MONITOR_PAGES;
      if (up) monitorPage = (monitorPage - 1 + MONITOR_PAGES) % MONITOR_PAGES;
      break;

    case MENU_PARAMS:
      if(bk) { menuState = MENU_MAIN; break; }
      if(up) subIndex = (subIndex - 1 + PARAM_MENU_COUNT) % PARAM_MENU_COUNT;
      if(dn) subIndex = (subIndex + 1) % PARAM_MENU_COUNT;
      if(sel){ 
        if (subIndex == 16) {
          selectedStepIdx = 0;
          menuState = MENU_CHUAN_STEPS;
        } else if (subIndex == 17) {
          selectedStepIdx = 0;
          menuState = MENU_TEST2_STEPS;
        } else if (subIndex == 18) {
          selectedStepIdx = 0;
          menuState = MENU_TEST3_STEPS;
        } else {
          editIndex = subIndex; 
          menuState = MENU_PARAMS_EDIT; 
        }
      }
      break;

    case MENU_PARAMS_EDIT:
      if(bk) { menuState = MENU_PARAMS; break; }
      if(up || dn) {
        if (editIndex < 5) {
          float *fVal = getParamFloatPtr(editIndex);
          if (fVal) *fVal = constrain(up ? *fVal + 0.05f : *fVal - 0.05f, 0.0f, 99.0f);
        } else {
          int step = (editIndex >= 7 && editIndex <= 10) ? 10 : 1;
          int iVal = getParamInt(editIndex);
          setParamInt(editIndex, up ? iVal + step : iVal - step);
        }
      }
      if(sel){ pendingSaveParams = true; menuState = MENU_PARAMS; }
      break;

    case MENU_CHUAN_STEPS:
      if (bk) { menuState = MENU_PARAMS; break; }
      if (up) selectedStepIdx = (selectedStepIdx - 1 + 18) % 18;
      if (dn) selectedStepIdx = (selectedStepIdx + 1) % 18;
      if (sel) {
        editStepField = 0; // Starts with Speed
        menuState = MENU_CHUAN_EDIT_STEP;
      }
      break;

    case MENU_CHUAN_EDIT_STEP:
      if (bk) { pendingSaveParams = true; menuState = MENU_CHUAN_STEPS; break; }
      if (up || dn) {
        if (editStepField == 0) {
          chuanSteps[selectedStepIdx].speed = constrain(up ? chuanSteps[selectedStepIdx].speed + 1 : chuanSteps[selectedStepIdx].speed - 1, -255, 255);
        } else {
          chuanSteps[selectedStepIdx].timeSec = constrain(up ? chuanSteps[selectedStepIdx].timeSec + 0.1f : chuanSteps[selectedStepIdx].timeSec - 0.1f, 0.1f, 60.0f);
        }
      }
      if (sel) {
        if (editStepField == 0) {
          editStepField = 1; // Transition from Speed to TimeSec
        } else {
          pendingSaveParams = true; // Save changes to Flash
          menuState = MENU_CHUAN_STEPS; // Confirm & Return to list
        }
      }
      break;

    case MENU_TEST2_STEPS:
      if (bk) { menuState = MENU_PARAMS; break; }
      if (up) selectedStepIdx = (selectedStepIdx - 1 + 19) % 19;
      if (dn) selectedStepIdx = (selectedStepIdx + 1) % 19;
      if (sel) {
        editStepField = 0;
        menuState = MENU_TEST2_EDIT_STEP;
      }
      break;

    case MENU_TEST2_EDIT_STEP:
      if (bk) { pendingSaveParams = true; menuState = MENU_TEST2_STEPS; break; }
      if (up || dn) {
        if (editStepField == 0) {
          test2Steps[selectedStepIdx].speed = constrain(up ? test2Steps[selectedStepIdx].speed + 1 : test2Steps[selectedStepIdx].speed - 1, -255, 255);
        } else {
          test2Steps[selectedStepIdx].timeSec = constrain(up ? test2Steps[selectedStepIdx].timeSec + 0.1f : test2Steps[selectedStepIdx].timeSec - 0.1f, 0.1f, 60.0f);
        }
      }
      if (sel) {
        if (editStepField == 0) {
          editStepField = 1;
        } else {
          pendingSaveParams = true;
          menuState = MENU_TEST2_STEPS;
        }
      }
      break;

    case MENU_TEST3_STEPS:
      if (bk) { menuState = MENU_PARAMS; break; }
      if (up) selectedStepIdx = (selectedStepIdx - 1 + 10) % 10;
      if (dn) selectedStepIdx = (selectedStepIdx + 1) % 10;
      if (sel) {
        editStepField = 0;
        menuState = MENU_TEST3_EDIT_STEP;
      }
      break;

    case MENU_TEST3_EDIT_STEP:
      if (bk) { pendingSaveParams = true; menuState = MENU_TEST3_STEPS; break; }
      if (up || dn) {
        if (editStepField == 0) {
          test3Steps[selectedStepIdx].speed = constrain(up ? test3Steps[selectedStepIdx].speed + 1 : test3Steps[selectedStepIdx].speed - 1, -255, 255);
        } else {
          test3Steps[selectedStepIdx].timeSec = constrain(up ? test3Steps[selectedStepIdx].timeSec + 0.1f : test3Steps[selectedStepIdx].timeSec - 0.1f, 0.1f, 60.0f);
        }
      }
      if (sel) {
        if (editStepField == 0) {
          editStepField = 1;
        } else {
          pendingSaveParams = true;
          menuState = MENU_TEST3_STEPS;
        }
      }
      break;

    case MENU_COMP:
      if (comp_isActive()) {
        if (bk) { comp_reset(); menuState = MENU_MAIN; }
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
        if(bk) { comp_reset(); menuState = MENU_MAIN; }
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
      if(bk) menuState = MENU_COMP; 
      break;

    default:
      break;
  }
}

void updateLCD() {
  if(xSemaphoreTake(i2cMutex, pdMS_TO_TICKS(100)) != pdTRUE) return;
  char buf[21];

  switch(menuState){
    case MENU_MAIN:
      displayListMenu(mainMenuItems, MAIN_MENU_COUNT, menuIndex, "=== ESP32 MASTER ===");
      break;

    case MENU_TEST_IO: {
      uint8_t d1 = io_ext.rawPCF1;
      uint8_t d2 = io_ext.rawPCF2;

      lcdLine(0, "=TEST IO (1=ON 0=OFF)=");
      snprintf(buf, 21, "P1: %02X | P2: %02X", d1, d2); lcdLine(1, buf);
      snprintf(buf, 21, "Dem: %2dq  SEL=0 BK=Out", io_ext.dispensedCount); lcdLine(2, buf);
      lcdLine(3, "Hold [BK] to Exit");
      break;
    }

    case MENU_MONITOR:
      switch(monitorPage){
        case 0:
          lcdLine(0,"=MPU9250 IMU=");
          snprintf(buf,21,"R:%5.1f  P:%5.1f deg", sensor.roll, sensor.pitch); lcdLine(1,buf);
          snprintf(buf,21,"Yaw: %6.1f deg", sensor.yaw);                      lcdLine(2,buf);
          lcdLine(3,"Page 1/4 | Hold BK:Exit");
          break;
        case 1:
          lcdLine(0,"=DISTANCE(mm)=");
          snprintf(buf,21,"F:%s B:%s mm", formatDist(sensor.dist[0]).c_str(), formatDist(sensor.dist[1]).c_str()); lcdLine(1,buf);
          snprintf(buf,21,"L:%s R:%s mm", formatDist(sensor.dist[2]).c_str(), formatDist(sensor.dist[3]).c_str()); lcdLine(2,buf);
          lcdLine(3,"Page 2/4 | Hold BK:Exit");
          break;
        case 2:
          lcdLine(0,"=LINE SENSOR=");
          snprintf(buf,21,"Bitmask: 0x%02X", sensor.line[0]);                 lcdLine(1,buf);
          snprintf(buf,21,"S1-5: %d%d%d%d%d", (sensor.line[0]>>4)&1, (sensor.line[0]>>3)&1, (sensor.line[0]>>2)&1, (sensor.line[0]>>1)&1, sensor.line[0]&1); lcdLine(2,buf);
          lcdLine(3,"Page 3/4 | Hold BK:Exit");
          break;
        case 3:
          lcdLine(0,"=ENCODERS=");
          snprintf(buf,21,"FL:%6d FR:%6d", sensor.enc[0], sensor.enc[1]);     lcdLine(1,buf);
          snprintf(buf,21,"RL:%6d RR:%6d", sensor.enc[2], sensor.enc[3]);     lcdLine(2,buf);
          lcdLine(3,"Page 4/4 | Hold BK:Exit");
          break;
      }
      break;

    case MENU_PARAMS: {
      int scroll = (subIndex >= VISIBLE_ROWS) ? subIndex - VISIBLE_ROWS + 1 : 0;
      lcdLine(0, "=CAI DAT THAM SO=");
      for (int r = 0; r < VISIBLE_ROWS; r++) {
        int i = r + scroll;
        if (i < PARAM_MENU_COUNT) {
          bool isSel = (i == subIndex);
          String s = isSel ? ">" : " ";
          if (i < 5) {
            float *fVal = getParamFloatPtr(i);
            snprintf(buf, 21, "%s: %.2f", paramDefs[i].name, fVal ? *fVal : 0.0f);
          } else if (i < 16) {
            snprintf(buf, 21, "%s: %d", paramDefs[i].name, getParamInt(i));
          } else {
            snprintf(buf, 21, "%s", paramDefs[i].name);
          }
          s += formatLcdLine(String(buf), isSel, 19);
          lcdLine(r + 1, s);
        } else {
          lcdLine(r + 1, "");
        }
      }
      break;
    }

    case MENU_PARAMS_EDIT: {
      lcdLine(0, "=EDIT PARAM=");
      snprintf(buf, 21, "%s", paramDefs[editIndex].name); lcdLine(1, buf);
      if (editIndex < 5) {
        float *fVal = getParamFloatPtr(editIndex);
        snprintf(buf, 21, "Gia tri: %.2f", fVal ? *fVal : 0.0f);
      } else {
        snprintf(buf, 21, "Gia tri: %d", getParamInt(editIndex));
      }
      lcdLine(2, buf);
      lcdLine(3, "[SEL]:Luu | [BK]:Huy");
      break;
    }

    case MENU_CHUAN_STEPS: {
      int scroll = (selectedStepIdx >= VISIBLE_ROWS) ? selectedStepIdx - VISIBLE_ROWS + 1 : 0;
      lcdLine(0, "=BUOC CHUAN (18)=");
      for (int r = 0; r < VISIBLE_ROWS; r++) {
        int i = r + scroll;
        if (i < 18) {
          bool isSel = (i == selectedStepIdx);
          snprintf(buf, 21, "B%02d: Spd%4d T%4.1fs", i + 1, chuanSteps[i].speed, chuanSteps[i].timeSec);
          String s = isSel ? ">" : " ";
          s += String(buf);
          lcdLine(r + 1, s);
        } else {
          lcdLine(r + 1, "");
        }
      }
      break;
    }

    case MENU_CHUAN_EDIT_STEP: {
      snprintf(buf, 21, "=EDIT CHUAN STEP %d=", selectedStepIdx + 1); lcdLine(0, buf);
      snprintf(buf, 21, "%sSpeed: %d", (editStepField == 0) ? ">" : " ", chuanSteps[selectedStepIdx].speed); lcdLine(1, buf);
      snprintf(buf, 21, "%sTimeSec: %.1fs", (editStepField == 1) ? ">" : " ", chuanSteps[selectedStepIdx].timeSec); lcdLine(2, buf);
      lcdLine(3, "[SEL]:Tiep/Luu [BK]:Luu");
      break;
    }

    case MENU_TEST2_STEPS: {
      int scroll = (selectedStepIdx >= VISIBLE_ROWS) ? selectedStepIdx - VISIBLE_ROWS + 1 : 0;
      lcdLine(0, "=TEST 2 STEPS (19)=");
      for (int r = 0; r < VISIBLE_ROWS; r++) {
        int i = r + scroll;
        if (i < 19) {
          bool isSel = (i == selectedStepIdx);
          snprintf(buf, 21, "B%02d: Spd%4d T%4.1fs", i + 1, test2Steps[i].speed, test2Steps[i].timeSec);
          String s = isSel ? ">" : " ";
          s += String(buf);
          lcdLine(r + 1, s);
        } else {
          lcdLine(r + 1, "");
        }
      }
      break;
    }

    case MENU_TEST2_EDIT_STEP: {
      snprintf(buf, 21, "=EDIT TEST2 STEP %d=", selectedStepIdx + 1); lcdLine(0, buf);
      snprintf(buf, 21, "%sSpeed: %d", (editStepField == 0) ? ">" : " ", test2Steps[selectedStepIdx].speed); lcdLine(1, buf);
      snprintf(buf, 21, "%sTimeSec: %.1fs", (editStepField == 1) ? ">" : " ", test2Steps[selectedStepIdx].timeSec); lcdLine(2, buf);
      lcdLine(3, "[SEL]:Tiep/Luu [BK]:Luu");
      break;
    }

    case MENU_TEST3_STEPS: {
      int scroll = (selectedStepIdx >= VISIBLE_ROWS) ? selectedStepIdx - VISIBLE_ROWS + 1 : 0;
      lcdLine(0, "=TEST 3 STEPS (10)=");
      for (int r = 0; r < VISIBLE_ROWS; r++) {
        int i = r + scroll;
        if (i < 10) {
          bool isSel = (i == selectedStepIdx);
          snprintf(buf, 21, "B%02d: Spd%4d T%4.1fs", i + 1, test3Steps[i].speed, test3Steps[i].timeSec);
          String s = isSel ? ">" : " ";
          s += String(buf);
          lcdLine(r + 1, s);
        } else {
          lcdLine(r + 1, "");
        }
      }
      break;
    }

    case MENU_TEST3_EDIT_STEP: {
      snprintf(buf, 21, "=EDIT TEST3 STEP %d=", selectedStepIdx + 1); lcdLine(0, buf);
      snprintf(buf, 21, "%sSpeed: %d", (editStepField == 0) ? ">" : " ", test3Steps[selectedStepIdx].speed); lcdLine(1, buf);
      snprintf(buf, 21, "%sTimeSec: %.1fs", (editStepField == 1) ? ">" : " ", test3Steps[selectedStepIdx].timeSec); lcdLine(2, buf);
      lcdLine(3, "[SEL]:Tiep/Luu [BK]:Luu");
      break;
    }

    case MENU_COMP:
      if (comp_isActive()) {
        comp_updateLCD();
      } else {
        lcdLine(0, "=GAN PHIM THI DAU=");
        snprintf(buf, 21, "%sBtn C1 -> %s", (activeCompProgram == 0) ? ">" : " ", formatLcdLine(assignableNames[btnC1_target], activeCompProgram == 0, 10).c_str()); lcdLine(1, buf);
        snprintf(buf, 21, "%sBtn C2 -> %s", (activeCompProgram == 1) ? ">" : " ", formatLcdLine(assignableNames[btnC2_target], activeCompProgram == 1, 10).c_str()); lcdLine(2, buf);
        snprintf(buf, 21, "%sBtn C3 -> %s", (activeCompProgram == 2) ? ">" : " ", formatLcdLine(assignableNames[btnC3_target], activeCompProgram == 2, 10).c_str()); lcdLine(3, buf);
      }
      break;

    case MENU_COMP_ASSIGN: {
      snprintf(buf, 21, "=ASSIGN BTN C%d=", activeCompProgram + 1); lcdLine(0, buf);
      snprintf(buf, 21, "Target: %s", formatLcdLine(assignableNames[assignSubIndex], true, 12).c_str()); lcdLine(1, buf);
      lcdLine(2, "Xoay num de chon");
      lcdLine(3, "[SEL]:Luu | [BK]:Huy");
      break;
    }

    default:
      break;
  }

  xSemaphoreGive(i2cMutex);
}

void MenuTask(void* pv) {
  vTaskDelay(pdMS_TO_TICKS(500));
  while (true) {
    int delta = 0;
    if (xSemaphoreTake(sensorMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
      portENTER_CRITICAL(&encoderMux);
      delta = menuDelta;
      menuDelta = 0;
      portEXIT_CRITICAL(&encoderMux);

      btnShortPress = menuShortPressFlag;
      btnLongPress  = menuLongPressFlag;
      menuShortPressFlag = false;
      menuLongPressFlag  = false;
      xSemaphoreGive(sensorMutex);
    }

    handleMenuInput(delta);

    if (pendingSaveParams) {
      pendingSaveParams = false;
      saveParams();
    }

    vTaskDelay(pdMS_TO_TICKS(20));
  }
}

void LCDTask(void* pv) {
  vTaskDelay(pdMS_TO_TICKS(500));
  while (true) {
    updateLCD();
    vTaskDelay(pdMS_TO_TICKS(100));
  }
}