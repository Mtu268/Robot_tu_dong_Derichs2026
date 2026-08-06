#include "hal/IO_Expander.h"
#include "config/global_sync.h"

// Thời gian khóa dập dội tối ưu (ms)
#define DEBOUNCE_LOCKOUT_MS  100

bool io_expander_init() {
  bool success = true;
  
  if (xSemaphoreTake(i2c1Mutex, pdMS_TO_TICKS(200)) == pdTRUE) {
    if (pcf1.begin()) {
      health.pcf1OK = true;
      pcf1.write8(0xFF); 
      Serial.println("[HAL_IO] PCF1 (0x20) initialized & pins pulled HIGH.");
    } else {
      health.pcf1OK = false;
      success = false;
      Serial.println("[HAL_IO] FAILED to connect PCF1 (0x20)!");
    }

    if (pcf2.begin()) {
      health.pcf2OK = true;
      pcf2.write8(0xFF); 
      Serial.println("[HAL_IO] PCF2 (0x21) initialized & pins pulled HIGH.");
    } else {
      health.pcf2OK = false;
      success = false;
      Serial.println("[HAL_IO] FAILED to connect PCF2 (0x21)!");
    }
    xSemaphoreGive(i2c1Mutex);
  }
  return success;
}

void io_expander_task(void* pv) {
  vTaskDelay(pdMS_TO_TICKS(100)); 

  static unsigned long lastPressStart = 0;
  static unsigned long lastPressStop  = 0;
  static unsigned long lastPressC1    = 0;
  static unsigned long lastPressC2    = 0;
  static unsigned long lastPressC3    = 0;
  static unsigned long lastPressC4    = 0;

  static bool prevRawStart = false;
  static bool prevRawStop  = false;
  static bool prevRawC1    = false;
  static bool prevRawC2    = false;
  static bool prevRawC3    = false;
  static bool prevRawC4    = false;

  while (true) {
    bool mutexTaken = false;
    uint8_t data1 = 0xFF; 
    uint8_t data2 = 0xFF;

    if (xSemaphoreTake(i2c1Mutex, pdMS_TO_TICKS(35)) == pdTRUE) {
      mutexTaken = true;
      if (health.pcf1OK) data1 = pcf1.read8();
      if (health.pcf2OK) data2 = pcf2.read8();
      xSemaphoreGive(i2c1Mutex);
    }

    if (mutexTaken) {
      // Lưu trữ byte thô đọc từ PCF8574 để phục vụ màn hình TEST IO
      io_ext.rawPCF1 = data1;
      io_ext.rawPCF2 = data2;

      // Công tắc hành trình (PCF1 - P6, P7)
      io_ext.limit[0] = false;
      io_ext.limit[1] = !(data1 & (1 << 6));
      io_ext.limit[2] = !(data1 & (1 << 7));

      // Đọc trực tiếp mức điện áp thô (0 = Bấm nút, Active LOW)
      bool rawStart = !(data1 & (1 << 0)); // P0
      bool rawStop  = !(data1 & (1 << 1)); // P1
      bool rawC1    = !(data1 & (1 << 2)); // P2
      bool rawC2    = !(data1 & (1 << 3)); // P3
      bool rawC3    = !(data1 & (1 << 4)); // P4
      bool rawC4    = !(data1 & (1 << 5)); // P5

      unsigned long now = millis();

      if (rawStart && !prevRawStart && (now - lastPressStart > DEBOUNCE_LOCKOUT_MS)) {
        pcf_btnStart = true;
        lastPressStart = now;
        Serial.println("[HAL_IO] START Button Pressed!");
      }
      if (rawStop && !prevRawStop && (now - lastPressStop > DEBOUNCE_LOCKOUT_MS)) {
        pcf_btnStop = true;
        lastPressStop = now;
        Serial.println("[HAL_IO] STOP Button Pressed!");
      }
      if (rawC1 && !prevRawC1 && (now - lastPressC1 > DEBOUNCE_LOCKOUT_MS)) {
        pcf_btnC1 = true;
        lastPressC1 = now;
        Serial.println("[HAL_IO] C1 Button Pressed!");
      }
      if (rawC2 && !prevRawC2 && (now - lastPressC2 > DEBOUNCE_LOCKOUT_MS)) {
        pcf_btnC2 = true;
        lastPressC2 = now;
        Serial.println("[HAL_IO] C2 Button Pressed!");
      }
      if (rawC3 && !prevRawC3 && (now - lastPressC3 > DEBOUNCE_LOCKOUT_MS)) {
        pcf_btnC3 = true;
        lastPressC3 = now;
        Serial.println("[HAL_IO] C3 Button Pressed!");
      }
      if (rawC4 && !prevRawC4 && (now - lastPressC4 > DEBOUNCE_LOCKOUT_MS)) {
        pcf_btnC4 = true;
        lastPressC4 = now;
        Serial.println("[HAL_IO] C4 Button Pressed!");
      }

      prevRawStart = rawStart;
      prevRawStop  = rawStop;
      prevRawC1    = rawC1;
      prevRawC2    = rawC2;
      prevRawC3    = rawC3;
      prevRawC4    = rawC4;

      // Cảm biến tiệm cận (PCF2 - P0..P3)
      io_ext.proximity[0] = !(data2 & (1 << 0));
      io_ext.proximity[1] = !(data2 & (1 << 1));
      io_ext.proximity[2] = !(data2 & (1 << 2));
      io_ext.proximity[3] = !(data2 & (1 << 3));

      // PHÍM TẮT ĐỘC LẬP: Kích hoạt khi phát hiện cờ
      if (pcf_btnC1) { pcf_btnC1 = false; comp_prime_global(1, btnC1_target); }
      if (pcf_btnC2) { pcf_btnC2 = false; comp_prime_global(2, btnC2_target); }
      if (pcf_btnC3) { pcf_btnC3 = false; comp_prime_global(3, btnC3_target); }
      if (pcf_btnC4) { pcf_btnC4 = false; comp_prime_global(4, btnC4_target); }

      if (menuState != MENU_COMP && menuState != MENU_TEST_IO) {
        if (pcf_btnStart) {
          pcf_btnStart = false; 
          if (!robotRunning) {
            resetIMUToZero(); 
            robotRunning = true;
            currentMode = MODE_AUTO;
            Serial.println("[PCF] START -> Launching Auton Program!");
          }
        }

        if (pcf_btnStop) {
          pcf_btnStop = false; 
          if (robotRunning) {
            cmdStop();
            setRuloSpeed(0);
            robotRunning = false;
            currentMode = MODE_IDLE;
            Serial.println("[PCF] STOP -> Halting robot motors.");
          }
        }
      }

      // Khóa an toàn chủ động
      if (robotRunning && (io_ext.proximity[0] || io_ext.proximity[1] || io_ext.limit[1] || io_ext.limit[2])) {
         cmdBrake();
         setRuloSpeed(0);
         robotRunning = false;
         currentMode = MODE_IDLE;
      }
    }

    vTaskDelay(pdMS_TO_TICKS(20));
  }
}