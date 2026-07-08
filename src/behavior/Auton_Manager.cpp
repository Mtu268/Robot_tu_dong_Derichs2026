#include "Auton_Manager.h"
#include "config/global_sync.h"

// ============================================================
//  CẤP PHÁT BỘ NHỚ VẬT LÝ CHO CÁC BIẾN TRẠNG THÁI THI ĐẤU
// ============================================================
int subStep = 0;
unsigned long stateTimer = 0;
float ramped_vx = 0.0f;
float ramped_vy = 0.0f;
float ramped_w  = 0.0f;

// Cấp phát mảng tên 11 chương trình / hành động thi đấu
const char* assignableNames[TOTAL_ASSIGNABLE] = {
  "1.Red Att Left",
  "2.Blue Att Right",
  "3.Slope Obstan",
  "4.Full Match",
  "5.Grip Challenge",
  "6.Circle Constant", 
  "7.Circle Spin",     
  "8.Traj 30cm 45deg",    
  "9.Action:Test Motor",  
  "Action: Cali MPU",     
  "Action: Go Home"       
};

// Khởi tạo các biến điều phối trạng thái thi đấu
CompRuntime comp;

// --- GỬI LỆNH TRỰC TIẾP LÊN RELAY SLAVE ---
void setRelay(int channel, bool state) {
  if (xSemaphoreTake(uartTxMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
    MegaSerial.printf("$RELAY,%d,%d\n", channel, state ? 1 : 0);
    xSemaphoreGive(uartTxMutex);
  }
}

// --- HÀM DI CHUYỂN CÓ GIA TỐC MƯỢT ---
void cmdMoveRamped(int target_vx, int target_vy, int target_w) {
  float accel_rate = 3.0f;  
  float decel_rate = 10.0f; 
  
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

// --- QUẢN LÝ TIẾN TRÌNH CẬP NHẬT PHÍM BẤM THI ĐẤU ---
void comp_update() {
  if (pcf_btnStop && comp.state != COMP_IDLE) {
    comp.state = COMP_STOPPING;
    comp.stateStartMs = millis();
    cmdStop();
    return;
  }

  switch (comp.state) {
    case COMP_IDLE:
      if (pcf_btnC1) { 
        currentPressedBtn = 1;
        primedTarget = btnC1_target;
        comp.state = COMP_PRIMED;
        comp.stateStartMs = millis();
        pcf_btnC1 = false; 
      }
      else if (pcf_btnC2) { 
        currentPressedBtn = 2;
        primedTarget = btnC2_target;
        comp.state = COMP_PRIMED;
        comp.stateStartMs = millis();
        pcf_btnC2 = false; 
      }
      else if (pcf_btnC3) { 
        currentPressedBtn = 3;
        primedTarget = btnC3_target;
        comp.state = COMP_PRIMED;
        comp.stateStartMs = millis();
        pcf_btnC3 = false; 
      }
      break;

    case COMP_PRIMED:
      if (pcf_btnStart) {
        resetIMUToZero(); 
        comp.state = COMP_RUNNING;
        comp.stateStartMs = millis();
        subStep = 0;
        ramped_vx = 0.0f; ramped_vy = 0.0f; ramped_w  = 0.0f;
        pcf_btnStart = false; 
      }
      break;

    case COMP_RUNNING:
      executeAutonTask(); // Gọi hàm chạy kịch bản từ file Auton_Strategies.cpp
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

// --- CÁC HÀM TIỆN ÍCH KHỞI CHẠY THI ĐẤU ---
void comp_prime_global(int button, int target) {
  currentPressedBtn = button;
  primedTarget = target;
  comp.state = COMP_PRIMED;
  comp.stateStartMs = millis();
  menuState = MENU_COMP; 
}

void comp_start() {
  if (comp.state == COMP_IDLE) {
    int targetBtn = activeCompProgram % 3; 
    if (targetBtn == 0)      btnC1_target = (btnC1_target + 1) % TOTAL_ASSIGNABLE;
    else if (targetBtn == 1) btnC2_target = (btnC2_target + 1) % TOTAL_ASSIGNABLE;
    else if (targetBtn == 2) btnC3_target = (btnC3_target + 1) % TOTAL_ASSIGNABLE;
    saveParams(); 
  }
}

void comp_pause() { cmdBrake(); }
void comp_resume() { comp.state = COMP_RUNNING; }

void comp_reset() {
  cmdBrake();
  for (int i = 0; i < 16; i++) setRelay(i, false);
  comp.state = COMP_IDLE;
  primedTarget = -1;
  currentPressedBtn = 0;
  subStep = 0;
  pcf_btnStart = false; pcf_btnStop = false;
  pcf_btnC1 = false; pcf_btnC2 = false; pcf_btnC3 = false;
  ramped_vx = 0.0f; ramped_vy = 0.0f; ramped_w = 0.0f;
  menuState = MENU_MAIN; 
}

bool comp_isActive() { return (comp.state != COMP_IDLE); }

void comp_updateLCD() {
  char buf[21];
  if (comp.state == COMP_IDLE) {
    lcdLine(0, "=== PHIM TAT C1-C3 ===");
    int selBtn = activeCompProgram % 3;
    snprintf(buf, 21, "%cC1:%s", (selBtn==0)?'>':' ', formatLcdLine(assignableNames[btnC1_target], selBtn==0, 16).c_str()); lcdLine(1, buf);
    snprintf(buf, 21, "%cC2:%s", (selBtn==1)?'>':' ', formatLcdLine(assignableNames[btnC2_target], selBtn==1, 16).c_str()); lcdLine(2, buf);
    snprintf(buf, 21, "%cC3:%s", (selBtn==2)?'>':' ', formatLcdLine(assignableNames[btnC3_target], selBtn==2, 16).c_str()); lcdLine(3, buf);
  }
  else if (comp.state == COMP_PRIMED) {
    lcdLine(0, "=== PROGRAM READY ===");
    snprintf(buf, 21, "Btn C%d -> Ready!", currentPressedBtn); lcdLine(1, buf);
    snprintf(buf, 21, "Run: %s", formatLcdLine(assignableNames[primedTarget], true, 15).c_str()); lcdLine(2, buf);
    lcdLine(3, "Press [START] to Run");
  }
  else if (comp.state == COMP_RUNNING) {
    lcdLine(0, "=== ACTIVE RUN ===");
    snprintf(buf, 21, "C%d:%s", currentPressedBtn, formatLcdLine(assignableNames[primedTarget], true, 16).c_str()); lcdLine(1, buf);
    snprintf(buf, 21, "Step: %d | Time: %ds", subStep, (millis() - comp.stateStartMs)/1000); lcdLine(2, buf);
    snprintf(buf, 21, "Y:%5.1f P:%4.1f R:%4.1f", sensor.yaw, sensor.pitch, sensor.roll); lcdLine(3, buf);
  }
  else if (comp.state == COMP_STOPPING) {
    lcdLine(0, "=== SAFE STOP ===");
    lcdLine(1, "Stopping robot...");
    lcdLine(2, "Please wait...");
  }
}
