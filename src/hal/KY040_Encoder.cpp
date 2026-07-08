#include "hal/KY040_Encoder.h"
#include "config/global_sync.h"

// ĐỊNH NGHĨA CÁC BIẾN CHỈ SỬ DỤNG NỘI BỘ TRONG TÁC VỤ ENCODER (LOCAL GLOBALS)
static const int8_t ENC_TABLE[16] = {
  0, -1, +1,  0,
  +1,  0,  0, -1,
  -1,  0,  0, +1,
  0, +1, -1,  0
};

volatile uint8_t encState = 0;
volatile int     encDelta = 0;

#define BTN_LONG_MS     600
#define BTN_DEBOUNCE_MS 30

unsigned long btnPressTime = 0;
bool btnWasDown   = false;
bool btnLongFired = false;

// --- HÀM ISR ĐỌC XUNG XOAY VÔ CẤP (NGẮT CỨNG TỐC ĐỘ CAO) ---
void IRAM_ATTR encoderISR() {
  uint8_t cur = (digitalRead(18) << 1) | digitalRead(19); // Đọc nhanh chân ENC_A (18) và ENC_B (19)
  encState = ((encState << 2) | cur) & 0x0F;
  int8_t dir = ENC_TABLE[encState];
  if (dir != 0) encDelta += dir;
}

int readEncoderDelta() {
  portDISABLE_INTERRUPTS();
  int d = encDelta;
  encDelta = 0;
  portENABLE_INTERRUPTS();
  return d;
}

// --- ĐỌC VÀ CHỐNG RUNG NÚT NHẤN TÍCH HỢP TRÊN NÚM XOAY ---
void readButton() {
  btnShortPress = false;
  btnLongPress  = false;
  bool down = (digitalRead(23) == LOW); // ENC_BTN chân 23
  unsigned long now = millis();
  
  if (down && !btnWasDown) {
    btnPressTime = now; 
    btnWasDown = true; 
    btnLongFired = false;
  } else if (down && btnWasDown) {
    if (!btnLongFired && (now - btnPressTime >= BTN_LONG_MS)) {
      btnLongPress = true; 
      btnLongFired = true;
    }
  } else if (!down && btnWasDown) {
    if (!btnLongFired && (now - btnPressTime >= BTN_DEBOUNCE_MS)) {
      btnShortPress = true;
    }
    btnWasDown = false;
  }
}

// --- TÁC VỤ RTOS QUẢN LÝ TƯƠNG TÁC XOAY MENU (CORE 0) ---
void encoder_task(void* pv) {
  int static staticAccum = 0;
  // Cấu hình kéo trở lên cho các chân phần cứng núm xoay KY-040
  pinMode(18, INPUT_PULLUP);
  pinMode(19, INPUT_PULLUP);
  pinMode(23, INPUT_PULLUP);
  
  encState = (digitalRead(18) << 1) | digitalRead(19);
  attachInterrupt(digitalPinToInterrupt(18), encoderISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(19), encoderISR, CHANGE);

  while(true) {
    staticAccum += readEncoderDelta();
    // Giảm chấn rung: Cứ xoay đủ 4 nấc cơ học KY-040 mới tính là 1 đơn vị menuDelta
    if(staticAccum >= 4)  { 
      portENTER_CRITICAL(&encoderMux); 
      menuDelta++; 
      portEXIT_CRITICAL(&encoderMux); 
      staticAccum = 0; 
    }
    if(staticAccum <= -4) { 
      portENTER_CRITICAL(&encoderMux); 
      menuDelta--; 
      portEXIT_CRITICAL(&encoderMux); 
      staticAccum = 0; 
    }
    
    readButton();
    if(btnShortPress) menuShortPressFlag = true;
    if(btnLongPress)  menuLongPressFlag  = true;
    
    vTaskDelay(pdMS_TO_TICKS(1));
  }
}