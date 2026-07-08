#include "hal/IMU_Manager.h"
#include "config/global_sync.h"

// ============================================================
//  CÔNG TẮC MỀM KIỂM TRA TRANH CHẤP BUS I2C_1 (WIRE1)
// ============================================================
//  1 : VÔ HIỆU HÓA HOÀN TOÀN MPU (Giải phóng 100% bus Wire1 cho PCF8574)
//  0 : KÍCH HOẠT LẠI MPU Ở CHẾ ĐỘ TIÊU CHUẨN AN TOÀN (50Hz)
// ============================================================
#define DISABLE_MPU_FOR_TESTING 0

// --- ĐỊNH NGHĨA THANH GHI PHẦN CỨNG MPU9250 TIÊU CHUẨN ---
#define MPU_ADDR            0x68
#define MPU_REG_CONFIG      0x1A
#define MPU_REG_GYRO_CFG    0x1B
#define MPU_REG_ACCEL_CFG   0x1C
#define MPU_REG_ACCEL_CFG2  0x1D
#define MPU_REG_PWR_MGMT1   0x6B
#define MPU_REG_WHO_AM_I    0x75
#define MPU_REG_DATA_START  0x3B // 14 Bytes bắt đầu từ ACCEL_XOUT_H

// Sai số tĩnh (bias) của Gyroscope
static float bias_gx = 0.0f;
static float bias_gy = 0.0f;
static float bias_gz = 0.0f;

// Biến tích lũy góc phẳng Yaw
static float rawYawAccum = 0.0f;

// Hàm ghi thanh ghi I2C an toàn trực tiếp
static void writeRegister(uint8_t reg, uint8_t val) {
  Wire1.beginTransmission(MPU_ADDR);
  Wire1.write(reg);
  Wire1.write(val);
  Wire1.endTransmission();
}

bool imu_init() {
  // SỬA LỖI CHÍ MẠNG: Luôn khởi động Wire1 bất kể MPU có bị vô hiệu hóa hay không!
  Wire1.begin(SDA1_PIN, SCL1_PIN, 400000);
  Wire1.setTimeOut(4); // Rút ngắn timeout I2C xuống 4ms để ngăn kẹt luồng
  delay(10);

#if DISABLE_MPU_FOR_TESTING == 1
  Serial.println("[HAL_IMU] >>> TEST MODE: MPU9250 IS TEMPORARILY DISABLED! <<<");
  Serial.println("[HAL_IMU] Wire1 is now 100% dedicated to PCF8574 expanders.");
  health.mpuOK = false;
  return false; // Trả về false để hệ thống không cố gắng đọc MPU
#else
  // 1. Reset cứng chip MPU9250 về mặc định
  writeRegister(MPU_REG_PWR_MGMT1, 0x80);
  delay(50);

  // 2. Đánh thức chip và chọn nguồn xung thạch anh Gyro Z ổn định
  writeRegister(MPU_REG_PWR_MGMT1, 0x01);
  
  // 3. Cấu hình dải đo Gyroscope kịch trần ±2000 deg/s (Độ nhạy: 16.4 LSB per deg/s)
  writeRegister(MPU_REG_GYRO_CFG, 0x18);
  
  // 4. Cấu hình dải đo Accelerometer ±16g (Độ nhạy: 2048 LSB per g)
  writeRegister(MPU_REG_ACCEL_CFG, 0x18);

  // 5. Kích hoạt bộ lọc thông thấp phần cứng dập rung động (DLPF 41Hz)
  writeRegister(MPU_REG_CONFIG, 0x03);
  writeRegister(MPU_REG_ACCEL_CFG2, 0x03);
  delay(10);

  // Kiểm tra WHO_AM_I để xác nhận kết nối vật lý thực tế
  Wire1.beginTransmission(MPU_ADDR);
  Wire1.write(MPU_REG_WHO_AM_I);
  if (Wire1.endTransmission(false) == 0) {
    Wire1.requestFrom((uint8_t)MPU_ADDR, (uint8_t)1);
    uint8_t who = Wire1.read();
    Serial.printf("[HAL_IMU] MPU WHO_AM_I checked: 0x%02X - Initialized successfully!\n", who);
  } else {
    Serial.println("[HAL_IMU] Initializing MPU9250 FAILED! Device not found on I2C_1.");
    health.mpuOK = false;
    return false;
  }

  // --- HIỆU CHUẨN TĨNH NHANH KHI KHỞI ĐỘNG (FAST BIAS CALIBRATION) ---
  Serial.println("[HAL_IMU] Automatically balancing Gyro bias... Please keep the robot still!");
  long sum_gx = 0, sum_gy = 0, sum_gz = 0;
  int sampleCount = 100; // Lấy mẫu nhanh 100 lần (~200ms)
  int validSamples = 0;

  for (int i = 0; i < sampleCount; i++) {
    Wire1.beginTransmission(MPU_ADDR);
    Wire1.write(0x43); // Địa chỉ thanh ghi GYRO_XOUT_H
    if (Wire1.endTransmission(false) == 0) {
      Wire1.requestFrom((uint8_t)MPU_ADDR, (uint8_t)6);
      if (Wire1.available() == 6) {
        sum_gx += (int16_t)((Wire1.read() << 8) | Wire1.read());
        sum_gy += (int16_t)((Wire1.read() << 8) | Wire1.read());
        sum_gz += (int16_t)((Wire1.read() << 8) | Wire1.read());
        validSamples++;
      }
    }
    delay(2);
  }

  if (validSamples > 0) {
    bias_gx = (float)sum_gx / validSamples;
    bias_gy = (float)sum_gy / validSamples;
    bias_gz = (float)sum_gz / validSamples;
    Serial.printf("[HAL_IMU] Offsets balancing complete! Gyro Bias -> X:%.1f, Y:%.1f, Z:%.1f\n", bias_gx, bias_gy, bias_gz);
  }

  rawYawAccum = 0.0f;
  cf_yaw = 0.0f;
  health.mpuOK = true;
  return true;
#endif
}

void imu_read_task(void* pv) {
  vTaskDelay(pdMS_TO_TICKS(150));
  unsigned long lastTime = micros();
  int consecutiveFails = 0;
  unsigned long lastReconnectAttempt = 0;

  // Khai báo các trạng thái Complementary Filter nguyên bản, KHÔNG bị trừ offset mỗi chu kỳ
  static float filterRoll = 0.0f;
  static float filterPitch = 0.0f;

  while(true) {
#if DISABLE_MPU_FOR_TESTING == 1
    vTaskDelay(pdMS_TO_TICKS(100));
#else
    if (health.mpuOK) {
      bool readSuccess = false;
      bool mutexTaken = false;

      if (xSemaphoreTake(i2c1Mutex, pdMS_TO_TICKS(20)) == pdTRUE) {
        mutexTaken = true;
        Wire1.beginTransmission(MPU_ADDR);
        Wire1.write(MPU_REG_DATA_START);
        if (Wire1.endTransmission(false) == 0) {
          Wire1.requestFrom((uint8_t)MPU_ADDR, (uint8_t)14);
          if (Wire1.available() == 14) {
            int16_t raw_ax = (Wire1.read() << 8) | Wire1.read();
            int16_t raw_ay = (Wire1.read() << 8) | Wire1.read();
            int16_t raw_az = (Wire1.read() << 8) | Wire1.read();
            int16_t raw_temp = (Wire1.read() << 8) | Wire1.read(); 
            int16_t raw_gx = (Wire1.read() << 8) | Wire1.read();
            int16_t raw_gy = (Wire1.read() << 8) | Wire1.read(); 
            int16_t raw_gz = (Wire1.read() << 8) | Wire1.read();
            
            readSuccess = true;
            consecutiveFails = 0;

            unsigned long now = micros();
            float dt = (float)(now - lastTime) / 1000000.0f;
            lastTime = now;
            if (dt <= 0.0f || dt > 0.1f) dt = 0.02f;

            // Quy đổi sang đơn vị Vật lý thực tế
            float gx = ((float)raw_gx - bias_gx) / 16.4f;
            float gy = ((float)raw_gy - bias_gy) / 16.4f;
            float gz = ((float)raw_gz - bias_gz) / 16.4f;

            float ax = (float)raw_ax / 2048.0f;
            float ay = (float)raw_ay / 2048.0f;
            float az = (float)raw_az / 2048.0f;

            // Lọc dập tắt trôi dạt tĩnh (Static Deadzone Filter)
            if (abs(gx) < 0.15f) gx = 0.0f;
            if (abs(gy) < 0.15f) gy = 0.0f;
            if (abs(gz) < 0.15f) gz = 0.0f;

            rawYawAccum += gz * dt;
            cf_yaw = rawYawAccum;

            // Tính toán góc nghiêng thô dựa trên lực hấp dẫn của Trái Đất (Accelerometer)
            float accelPitch = atan2(-ax, sqrt(ay * ay + az * az)) * RAD_TO_DEG;
            float accelRoll  = atan2(ay, az) * RAD_TO_DEG;

            // Tính toán bộ lọc bù (Complementary Filter) sạch hoàn toàn
            filterRoll  = 0.98f * (filterRoll  + gx * dt) + 0.02f * accelRoll;
            filterPitch = 0.98f * (filterPitch + gy * dt) + 0.02f * accelPitch;

            if (xSemaphoreTake(sensorMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
              // Áp dụng offset tỷ lệ 1-đến-1 thuần túy ở đầu ra, loại bỏ hoàn toàn việc cộng dồn 50 lần!
              sensor.roll  = filterRoll  - params.rollOffset;
              sensor.pitch = filterPitch - params.pitchOffset;
              sensor.yaw   = rawYawAccum - params.yawOffset;

              while (sensor.yaw > 180.0f)  sensor.yaw -= 360.0f;
              while (sensor.yaw < -180.0f) sensor.yaw += 360.0f;

              sensor.accelX = ax;
              sensor.accelY = ay;
              sensor.accelZ = az;
              xSemaphoreGive(sensorMutex);
            }
          }
        }
        xSemaphoreGive(i2c1Mutex);
      }

      if (mutexTaken && !readSuccess) {
        consecutiveFails++;
        if (consecutiveFails >= 30) { 
          health.mpuOK = false;
          Serial.println("[HAL_IMU] Real hardware communication with MPU lost! Entering reconnect mode...");
        }
      }
    } else {
      unsigned long nowMs = millis();
      if (nowMs - lastReconnectAttempt > 2000) {
        lastReconnectAttempt = nowMs;
        Serial.println("[HAL_IMU] Re-scanning I2C bus to recover MPU9250...");
        
        bool setupSuccess = false;
        if (xSemaphoreTake(i2c1Mutex, pdMS_TO_TICKS(50)) == pdTRUE) {
          writeRegister(MPU_REG_PWR_MGMT1, 0x80);
          delay(40);
          writeRegister(MPU_REG_PWR_MGMT1, 0x01);
          writeRegister(MPU_REG_GYRO_CFG, 0x18);
          writeRegister(MPU_REG_ACCEL_CFG, 0x18);
          writeRegister(MPU_REG_CONFIG, 0x03);
          writeRegister(MPU_REG_ACCEL_CFG2, 0x03);
          
          Wire1.beginTransmission(MPU_ADDR);
          Wire1.write(MPU_REG_WHO_AM_I);
          if (Wire1.endTransmission(false) == 0) {
            setupSuccess = true;
          }
          xSemaphoreGive(i2c1Mutex);
        }

        if (setupSuccess) {
          health.mpuOK = true;
          consecutiveFails = 0;
          rawYawAccum = 0.0f;
          filterRoll = 0.0f;
          filterPitch = 0.0f;
          lastTime = micros();
          Serial.println("[HAL_IMU] RECOVERY SUCCESSFUL! MPU9250 is back online, angles zeroed.");
        }
      }
      vTaskDelay(pdMS_TO_TICKS(100));
    }

    vTaskDelay(pdMS_TO_TICKS(20));
#endif
  }
}