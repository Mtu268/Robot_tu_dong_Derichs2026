#include "hal/IO_Expander.h"
#include "config/global_sync.h"

// Thời gian khóa phím (Lockout deadtime) tránh dội nút bấm (ms)
#define DEBOUNCE_LOCKOUT_MS  150

bool io_expander_init() {
  bool success = true;
  
  // Lấy khóa mutex để khởi tạo I2C an toàn lúc khởi động
  if (xSemaphoreTake(i2c1Mutex, pdMS_TO_TICKS(100)) == pdTRUE) {
    // Thử kết nối với chip PCF1 (Địa chỉ 0x20)
    if (pcf1.begin()) {
      health.pcf1OK = true;
      Serial.println("[HAL_IO] Connected successfully to PCF1 (0x20).");
    } else {
      health.pcf1OK = false;
      success = false;
      Serial.println("[HAL_IO] FAILED to connect to PCF1 (0x20)!");
    }

    // Thử kết nối với chip PCF2 (Địa chỉ 0x21)
    if (pcf2.begin()) {
      health.pcf2OK = true;
      Serial.println("[HAL_IO] Connected successfully to PCF2 (0x21).");
    } else {
      health.pcf2OK = false;
      success = false;
      Serial.println("[HAL_IO] FAILED to connect to PCF2 (0x21)!");
    }
    xSemaphoreGive(i2c1Mutex);
  }
  return success;
}

void io_expander_task(void* pv) {
  vTaskDelay(pdMS_TO_TICKS(100)); // Đợi hệ thống điện áp ổn định

  // Các biến lưu mốc thời gian khóa dập dội (Lockout Debouncing)
  static unsigned long lastPressStart = 0;
  static unsigned long lastPressStop  = 0;
  static unsigned long lastPressC1    = 0;
  static unsigned long lastPressC2    = 0;
  static unsigned long lastPressC3    = 0;

  // Trạng thái nút bấm ở chu kỳ trước để bắt sườn xuống (Falling Edge)
  static bool prevRawStart = false;
  static bool prevRawStop  = false;
  static bool prevRawC1    = false;
  static bool prevRawC2    = false;
  static bool prevRawC3    = false;

  while (true) {
    bool mutexTaken = false;
    uint8_t data1 = 0xFF; // Mặc định kéo lên HIGH (không có nút bấm)
    uint8_t data2 = 0xFF;

    // Chiếm dụng bus cực ngắn (thời hạn tối đa 5ms) tránh làm nghẽn MPU
    if (xSemaphoreTake(i2c1Mutex, pdMS_TO_TICKS(5)) == pdTRUE) {
      mutexTaken = true;
      if (health.pcf1OK) data1 = pcf1.read8();
      if (health.pcf2OK) data2 = pcf2.read8();
      xSemaphoreGive(i2c1Mutex);
    }

    if (mutexTaken) {
      // --- PHÂN TÍCH CHIP 1 (0x20) -> NÚT BẤM & CÔNG TẮC HÀNH TRÌNH ---
      // Đọc 3 công tắc hành trình gắn vào chân P5, P6, P7 (Active LOW)
      io_ext.limit[0] = !(data1 & (1 << 5));
      io_ext.limit[1] = !(data1 & (1 << 6));
      io_ext.limit[2] = !(data1 & (1 << 7));

      // Đọc trạng thái vật lý thô của 5 nút bấm (P0 -> P4)
      bool rawStart = !(data1 & (1 << 0));
      bool rawStop  = !(data1 & (1 << 1));
      bool rawC1    = !(data1 & (1 << 2));
      bool rawC2    = !(data1 & (1 << 3));
      bool rawC3    = !(data1 & (1 << 4));

      unsigned long now = millis();

      // Áp dụng thuật toán Zero-Latency Edge-Triggered Lockout cho từng nút bấm:
      if (rawStart && !prevRawStart && (now - lastPressStart > DEBOUNCE_LOCKOUT_MS)) {
        pcf_btnStart = true;
        lastPressStart = now;
        Serial.println("[HAL_IO] Button START triggered!");
      }
      if (rawStop && !prevRawStop && (now - lastPressStop > DEBOUNCE_LOCKOUT_MS)) {
        pcf_btnStop = true;
        lastPressStop = now;
        Serial.println("[HAL_IO] Button STOP triggered!");
      }
      if (rawC1 && !prevRawC1 && (now - lastPressC1 > DEBOUNCE_LOCKOUT_MS)) {
        pcf_btnC1 = true;
        lastPressC1 = now;
        Serial.println("[HAL_IO] Button C1 triggered!");
      }
      if (rawC2 && !prevRawC2 && (now - lastPressC2 > DEBOUNCE_LOCKOUT_MS)) {
        pcf_btnC2 = true;
        lastPressC2 = now;
        Serial.println("[HAL_IO] Button C2 triggered!");
      }
      if (rawC3 && !prevRawC3 && (now - lastPressC3 > DEBOUNCE_LOCKOUT_MS)) {
        pcf_btnC3 = true;
        lastPressC3 = now;
        Serial.println("[HAL_IO] Button C3 triggered!");
      }

      // Cập nhật trạng thái lịch sử cho chu kỳ sau
      prevRawStart = rawStart;
      prevRawStop  = rawStop;
      prevRawC1    = rawC1;
      prevRawC2    = rawC2;
      prevRawC3    = rawC3;

      // --- PHÂN TÍCH CHIP 2 (0x21) -> CẢM BIẾN TIỆM CẬN QUANG HỌC ---
      // Đọc 4 cảm biến tiệm cận gắn vào chân P0 -> P3 (Active LOW)
      io_ext.proximity[0] = !(data2 & (1 << 0));
      io_ext.proximity[1] = !(data2 & (1 << 1));
      io_ext.proximity[2] = !(data2 & (1 << 2));
      io_ext.proximity[3] = !(data2 & (1 << 3));

      // --- PHẢN HỒI EVENT-DRIVEN KHI NHẤN PHÍM NGOÀI MENU THI ĐẤU ---
      if (menuState != MENU_COMP) {
        if (pcf_btnStart) {
          pcf_btnStart = false; 
          if (!robotRunning) {
            resetIMUToZero(); 
            robotRunning = true;
            currentMode = MODE_AUTO;
            Serial.println("[PCF] External START -> Launching Auton Program!");
          }
        }

        if (pcf_btnStop) {
          pcf_btnStop = false; 
          if (robotRunning) {
            cmdStop();
            robotRunning = false;
            currentMode = MODE_IDLE;
            Serial.println("[PCF] External STOP -> Halting robot motors.");
          }
        }

        // Tự động nhảy vào menu thi đấu khi nhấn phím tắt C1-C3 ngoài màn hình chính
        if (pcf_btnC1)      { pcf_btnC1 = false; comp_prime_global(1, btnC1_target); }
        else if (pcf_btnC2) { pcf_btnC2 = false; comp_prime_global(2, btnC2_target); }
        else if (pcf_btnC3) { pcf_btnC3 = false; comp_prime_global(3, btnC3_target); }
      }

      // --- KHÓA AN TOÀN CHỦ ĐỘNG CƠ HỌC (ACTIVE SAFETY LOCK) ---
      if (robotRunning && (io_ext.proximity[0] || io_ext.proximity[1] || io_ext.limit[0])) {
         cmdBrake();
         robotRunning = false;
         currentMode = MODE_IDLE;
         Serial.println("[SAFETY_LOCK] Collision or proximity warning! Immediate halting triggered.");
      }
    }

    // Chu kỳ quét 25ms cực kỳ tối ưu, mượt phím bấm và chừa 95% thời gian cho MPU!
    vTaskDelay(pdMS_TO_TICKS(25)); 
  }
}