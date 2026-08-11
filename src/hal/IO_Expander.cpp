#include "hal/IO_Expander.h"
#include "behavior/Auton_Manager.h"
#include "config/global_sync.h"

#define DEBOUNCE_LOCKOUT_MS 100

void resetDispensedBallCount() {
  io_ext.dispensedCount = 0;
  Serial.println("[PROX_BALL] Dispensed counter reset to 0.");
}

bool io_expander_init() {
  bool success = true;
  
  if (xSemaphoreTake(i2c1Mutex, pdMS_TO_TICKS(200)) == pdTRUE) {
    if (pcf1.begin()) {
      health.pcf1OK = true;
      pcf1.write8(0xFF);
      Serial.println("[HAL_IO] PCF1 (0x20) connected.");
    } else {
      health.pcf1OK = false;
      success = false;
      Serial.println("[HAL_IO] PCF1 (0x20) FAILED!");
    }

    if (pcf2.begin()) {
      health.pcf2OK = true;
      pcf2.write8(0xFF);
      Serial.println("[HAL_IO] PCF2 (0x21) connected.");
    } else {
      health.pcf2OK = false;
      success = false;
      Serial.println("[HAL_IO] PCF2 (0x21) FAILED!");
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

  static bool lastBallAtOutletState = false;
  static unsigned long noBallStartMs = 0;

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
      io_ext.rawPCF1 = data1;
      io_ext.rawPCF2 = data2;

      io_ext.limit[0] = false;
      io_ext.limit[1] = !(data1 & (1 << 6));
      io_ext.limit[2] = !(data1 & (1 << 7));

      bool rawStart = !(data1 & (1 << 0));
      bool rawStop  = !(data1 & (1 << 1));
      bool rawC1    = !(data1 & (1 << 2));
      bool rawC2    = !(data1 & (1 << 3));
      bool rawC3    = !(data1 & (1 << 4));
      bool rawC4    = !(data1 & (1 << 5));

      unsigned long now = millis();

      if (rawStart && !prevRawStart && (now - lastPressStart > DEBOUNCE_LOCKOUT_MS)) {
        pcf_btnStart = true; lastPressStart = now;
      }
      if (rawStop && !prevRawStop && (now - lastPressStop > DEBOUNCE_LOCKOUT_MS)) {
        pcf_btnStop = true; lastPressStop = now;
      }
      if (rawC1 && !prevRawC1 && (now - lastPressC1 > DEBOUNCE_LOCKOUT_MS)) {
        pcf_btnC1 = true; lastPressC1 = now;
      }
      if (rawC2 && !prevRawC2 && (now - lastPressC2 > DEBOUNCE_LOCKOUT_MS)) {
        pcf_btnC2 = true; lastPressC2 = now;
      }
      if (rawC3 && !prevRawC3 && (now - lastPressC3 > DEBOUNCE_LOCKOUT_MS)) {
        pcf_btnC3 = true; lastPressC3 = now;
      }
      if (rawC4 && !prevRawC4 && (now - lastPressC4 > DEBOUNCE_LOCKOUT_MS)) {
        pcf_btnC4 = true; lastPressC4 = now;
      }

      prevRawStart = rawStart; prevRawStop = rawStop;
      prevRawC1 = rawC1; prevRawC2 = rawC2; prevRawC3 = rawC3; prevRawC4 = rawC4;

      bool currentHopperBall = !(data2 & (1 << 6)); 
      bool currentOutletBall = !(data2 & (1 << 7)); 

      io_ext.ballInHopper = currentHopperBall;
      io_ext.ballAtOutlet = currentOutletBall;

      io_ext.proximity[0] = currentHopperBall;
      io_ext.proximity[1] = currentOutletBall;
      io_ext.proximity[2] = !(data2 & (1 << 2));
      io_ext.proximity[3] = !(data2 & (1 << 3));

      if (currentHopperBall) {
        io_ext.hopperHasBall = true;
        noBallStartMs = 0;
      } else {
        if (noBallStartMs == 0) {
          noBallStartMs = millis();
        } else if (millis() - noBallStartMs >= 5000) {
          io_ext.hopperHasBall = false;
        }
      }

      if (currentOutletBall && !lastBallAtOutletState) {
        io_ext.dispensedCount++;
        Serial.printf("[PROX_BALL] Ball dispensed! Total: %d / %d\n", 
                      io_ext.dispensedCount, params.targetBallCount);
      }
      lastBallAtOutletState = currentOutletBall;

      if (menuState != MENU_TEST_IO) {
        if (pcf_btnC1) { pcf_btnC1 = false; comp_prime_global(1, btnC1_target); }
        if (pcf_btnC2) { pcf_btnC2 = false; comp_prime_global(2, btnC2_target); }
        if (pcf_btnC3) { pcf_btnC3 = false; comp_prime_global(3, btnC3_target); }
        if (pcf_btnC4) { pcf_btnC4 = false; comp_prime_global(4, btnC4_target); }

        if (menuState != MENU_COMP) {
          if (pcf_btnStart) {
            pcf_btnStart = false; 
            if (!robotRunning) {
              resetIMUToZero(); 
              robotRunning = true;
              currentMode = MODE_AUTO;
            }
          }

          if (pcf_btnStop) {
            pcf_btnStop = false; 
            if (robotRunning) {
              cmdStop();
              setRuloSpeed(0);
              robotRunning = false;
              currentMode = MODE_IDLE;
            }
          }
        }
      } else {
        pcf_btnC1 = false; pcf_btnC2 = false; pcf_btnC3 = false; pcf_btnC4 = false;
        pcf_btnStart = false; pcf_btnStop = false;
      }
    }

    vTaskDelay(pdMS_TO_TICKS(20));
  }
}