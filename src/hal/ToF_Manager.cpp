#include "hal/ToF_Manager.h"
#include "config/global_sync.h"

void i2c_bus_clear() {
  pinMode(I2C0_SDA_PIN, INPUT_PULLUP);
  pinMode(I2C0_SCL_PIN, OUTPUT);
  for (int i = 0; i < 9; i++) {
    digitalWrite(I2C0_SCL_PIN, LOW);
    delayMicroseconds(5);
    digitalWrite(I2C0_SCL_PIN, HIGH);
    delayMicroseconds(5);
  }
  Wire.begin(I2C0_SDA_PIN, I2C0_SCL_PIN, 100000);
}

bool tcaSelect(uint8_t ch) {
  if (ch > 7) return false;
  Wire.beginTransmission(TCA_I2C_ADDR);
  Wire.write(1 << ch);
  return (Wire.endTransmission() == 0);
}

bool init_single_sensor(int i) {
  uint8_t tcaCh = VL53_CHANNELS[i];

  if (!tcaSelect(tcaCh)) {
    health.vl53OK[i] = false;
    sensor.dist[i] = 9991; // Code 9991 -> Displays E1 on LCD
    return false;
  }
  delayMicroseconds(500);

  vl53[i].setBus(&Wire);
  if (vl53[i].init()) {
    vl53[i].setTimeout(35); // Tối ưu hóa Timeout cho tốc độ đọc tối đa (35ms)
    health.vl53OK[i] = true;
    Serial.printf("[HAL_TOF] Sensor [%d] on TCA CH%d init OK.\n", i, tcaCh);
    return true;
  } else {
    health.vl53OK[i] = false;
    sensor.dist[i] = 9992; // Code 9992 -> Displays E2 on LCD
    Serial.printf("[HAL_TOF] Sensor [%d] on TCA CH%d init FAIL!\n", i, tcaCh);
    return false;
  }
}

bool tof_init() {
  i2c_bus_clear();
  vTaskDelay(pdMS_TO_TICKS(200)); // Chờ 200ms cho điện áp 3.3V trên toàn mạch ổn định hoàn toàn

  bool allOK = true;
  if (xSemaphoreTake(i2cMutex, pdMS_TO_TICKS(500)) == pdTRUE) {
    for (int i = 0; i < 4; i++) {
      if (!init_single_sensor(i)) {
        allOK = false;
      }
      vTaskDelay(pdMS_TO_TICKS(5));
    }
    xSemaphoreGive(i2cMutex);
  }
  return allOK;
}

void read_single_tof(int idx, uint8_t tcaCh) {
  if (xSemaphoreTake(i2cMutex, pdMS_TO_TICKS(15)) == pdTRUE) {
    // 1. Chuyển kênh TCA9548A
    if (!tcaSelect(tcaCh)) {
      if (xSemaphoreTake(sensorMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
        sensor.dist[idx] = 9991; // E1: Lỗi TCA
        xSemaphoreGive(sensorMutex);
      }
      xSemaphoreGive(i2cMutex);
      return;
    }

    // 2. Tự động khôi phục mềm (Soft Auto-Recovery) nếu cảm biến vừa hết chập chớp nguồn
    if (!health.vl53OK[idx]) {
      vl53[idx].setBus(&Wire);
      if (vl53[idx].init()) {
        vl53[idx].setTimeout(35);
        health.vl53OK[idx] = true;
      } else {
        if (xSemaphoreTake(sensorMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
          sensor.dist[idx] = 9992; // E2: Lỗi ACK / Nguồn cảm biến
          xSemaphoreGive(sensorMutex);
        }
        xSemaphoreGive(i2cMutex);
        return;
      }
    }

    // 3. Đọc dữ liệu khoảng cách tốc độ cao
    uint16_t mm = vl53[idx].readRangeSingleMillimeters();

    if (xSemaphoreTake(sensorMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
      if (vl53[idx].timeoutOccurred()) {
        sensor.dist[idx] = 9993; // E3: Timeout
      } else if (mm == 0 || mm >= 8000) {
        sensor.dist[idx] = 9994; // E4: Out of range
      } else {
        // Áp dụng bù trừ sai số (ToF Offset)
        if (mm > params.tofOffset) {
          sensor.dist[idx] = mm - params.tofOffset;
        } else {
          sensor.dist[idx] = 0;
        }
      }
      xSemaphoreGive(sensorMutex);
    }
    xSemaphoreGive(i2cMutex);
  }
}

void tof_read_task(void* pv) {
  vTaskDelay(pdMS_TO_TICKS(300)); // Độ trễ nguồn cấp lúc cắm điện (Cold Boot POR Delay)

  while (true) {
    for (int i = 0; i < 4; i++) {
      read_single_tof(i, VL53_CHANNELS[i]);
      vTaskDelay(pdMS_TO_TICKS(2)); // Thời gian trễ tối tiểu (2ms) cho tốc độ quét siêu nhanh
    }
    vTaskDelay(pdMS_TO_TICKS(5)); // Trễ vòng lặp tối giản
  }
}