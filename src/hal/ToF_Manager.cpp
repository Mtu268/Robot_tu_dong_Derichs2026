#include "hal/ToF_Manager.h"
#include "config/global_sync.h"

bool tof_init() {
  bool ok = true;
  for (int i = 0; i < 4; i++) {
    tcaSelect(VL53_CHANNELS[i]);
    delay(10);
    if (!vl53[i].init()) {
      Serial.printf("[HAL_TOF] VL53L0X [%d] init FAIL!\n", i);
      health.vl53OK[i] = false;
      ok = false;
    } else {
      vl53[i].setTimeout(20);
      vl53[i].startContinuous(50);
      health.vl53OK[i] = true;
    }
  }
  return ok;
}

void read_single_tof(int idx, uint8_t tcaCh) {
  bool connected = false;
  if (xSemaphoreTake(i2cMutex, pdMS_TO_TICKS(3)) == pdTRUE) {
    tcaSelect(tcaCh);
    Wire.beginTransmission(0x29);
    connected = (Wire.endTransmission() == 0);
    
    if (connected) {
      if (!health.vl53OK[idx]) {
        if (vl53[idx].init()) {
          vl53[idx].setTimeout(10); 
          vl53[idx].startContinuous(50);
          health.vl53OK[idx] = true;
          Serial.printf("[HAL_TOF] VL53L0X [%d] RECONNECTED!\n", idx);
        }
      } else {
        uint16_t d = vl53[idx].readRangeContinuousMillimeters();
        if (!vl53[idx].timeoutOccurred()) {
          if (xSemaphoreTake(sensorMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
            // ÁP DỤNG TRỪ BÙ TOF OFFSET: Giúp đưa khoảng cách chạm sát về đúng 0 mm
            sensor.dist[idx] = (d > params.tofOffset) ? (d - params.tofOffset) : 0;
            xSemaphoreGive(sensorMutex);
          }
        } else {
          health.vl53OK[idx] = false;
        }
      }
    } else {
      health.vl53OK[idx] = false;
    }
    xSemaphoreGive(i2cMutex);
  }
}

void tof_read_f_task(void* pv) { while(true) { read_single_tof(0, TCA_CH_VL53_F); vTaskDelay(pdMS_TO_TICKS(40)); } }
void tof_read_b_task(void* pv) { while(true) { read_single_tof(1, TCA_CH_VL53_B); vTaskDelay(pdMS_TO_TICKS(40)); } }
void tof_read_l_task(void* pv) { while(true) { read_single_tof(2, TCA_CH_VL53_L); vTaskDelay(pdMS_TO_TICKS(40)); } }
void tof_read_r_task(void* pv) { while(true) { read_single_tof(3, TCA_CH_VL53_R); vTaskDelay(pdMS_TO_TICKS(40)); } }