#include "hal/IMU_Manager.h"
#include "config/global_sync.h"

#define DISABLE_MPU_FOR_TESTING 0

#define MPU_ADDR            0x68
#define MPU_REG_CONFIG      0x1A
#define MPU_REG_GYRO_CFG    0x1B
#define MPU_REG_ACCEL_CFG   0x1C
#define MPU_REG_ACCEL_CFG2  0x1D
#define MPU_REG_PWR_MGMT1   0x6B
#define MPU_REG_WHO_AM_I    0x75
#define MPU_REG_DATA_START  0x3B 

static float bias_gx = 0.0f;
static float bias_gy = 0.0f;
static float bias_gz = 0.0f;
static float rawYawAccum = 0.0f;

static void writeRegister(uint8_t reg, uint8_t val) {
  Wire1.beginTransmission(MPU_ADDR);
  Wire1.write(reg);
  Wire1.write(val);
  Wire1.endTransmission();
}

void resetIMUToZero() {
  if (xSemaphoreTake(sensorMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
    rawYawAccum = 0.0f;
    sensor.yaw  = 0.0f;
    xSemaphoreGive(sensorMutex);
  }
  Serial.println(F("[HAL_IMU] Yaw reference reset to 0.0 deg."));
}

bool imu_init() {
  Wire1.begin(I2C1_SDA_PIN, I2C1_SCL_PIN, 400000);
  Wire1.setTimeOut(4); 
  delay(10);

#if DISABLE_MPU_FOR_TESTING == 1
  health.mpuOK = false;
  return false; 
#else
  writeRegister(MPU_REG_PWR_MGMT1, 0x80);
  delay(50);
  
  writeRegister(MPU_REG_PWR_MGMT1, 0x01);
  
  writeRegister(MPU_REG_GYRO_CFG, 0x18);
  writeRegister(MPU_REG_ACCEL_CFG, 0x18);
  
  writeRegister(MPU_REG_CONFIG, 0x04);
  writeRegister(MPU_REG_ACCEL_CFG2, 0x04);
  delay(10);

  Wire1.beginTransmission(MPU_ADDR);
  Wire1.write(MPU_REG_WHO_AM_I);
  if (Wire1.endTransmission(false) == 0) {
    Wire1.requestFrom((uint8_t)MPU_ADDR, (uint8_t)1);
    uint8_t who = Wire1.read();
    Serial.printf("[HAL_IMU] MPU WHO_AM_I: 0x%02X - Initialized OK!\n", who);
  } else {
    Serial.println(F("[HAL_IMU] MPU9250 FAILED on I2C_1!"));
    health.mpuOK = false;
    return false;
  }

  Serial.println(F("[HAL_IMU] Measuring Gyro static bias (400 samples)... KEEP ROBOT STILL!"));
  long sum_gx = 0, sum_gy = 0, sum_gz = 0;
  int sampleCount = 400; 
  int validSamples = 0;

  for (int i = 0; i < sampleCount; i++) {
    Wire1.beginTransmission(MPU_ADDR);
    Wire1.write(0x43); 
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
    Serial.printf("[HAL_IMU] Calculated Static Gyro Bias -> X:%.2f, Y:%.2f, Z:%.2f\n", bias_gx, bias_gy, bias_gz);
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

  static float filterRoll = 0.0f;
  static float filterPitch = 0.0f;

  while(true) {
#if DISABLE_MPU_FOR_TESTING == 1
    vTaskDelay(pdMS_TO_TICKS(100));
#else
    if (health.mpuOK) {
      bool readSuccess = false;

      if (xSemaphoreTake(i2c1Mutex, pdMS_TO_TICKS(10)) == pdTRUE) {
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

            float gx = ((float)raw_gx - bias_gx) / 16.4f;
            float gy = ((float)raw_gy - bias_gy) / 16.4f;
            // Clockwise rotation increases positive Yaw
            float gz = -(((float)raw_gz - bias_gz) / 16.4f);

            float ax = (float)raw_ax / 2048.0f;
            float ay = (float)raw_ay / 2048.0f;
            float az = (float)raw_az / 2048.0f;

            // Small deadband filtering
            if (fabs(gz) < 0.25f) gz = 0.0f;
            if (fabs(gx) < 0.20f) gx = 0.0f;
            if (fabs(gy) < 0.20f) gy = 0.0f;

            rawYawAccum += gz * dt;
            cf_yaw = rawYawAccum;

            float accelPitch = atan2(-ax, sqrt(ay * ay + az * az)) * RAD_TO_DEG;
            float accelRoll  = atan2(ay, az) * RAD_TO_DEG;

            filterRoll  = 0.98f * (filterRoll  + gx * dt) + 0.02f * accelRoll;
            filterPitch = 0.98f * (filterPitch + gy * dt) + 0.02f * accelPitch;

            if (xSemaphoreTake(sensorMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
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

      if (!readSuccess) {
        consecutiveFails++;
        if (consecutiveFails >= 30) {
          health.mpuOK = false;
          Serial.println(F("[HAL_IMU] MPU9250 communication lost! Reconnecting..."));
        }
      }
    } else {
      unsigned long nowMs = millis();
      if (nowMs - lastReconnectAttempt > 2000) {
        lastReconnectAttempt = nowMs;
        bool setupSuccess = false;
        if (xSemaphoreTake(i2c1Mutex, pdMS_TO_TICKS(50)) == pdTRUE) {
          writeRegister(MPU_REG_PWR_MGMT1, 0x80);
          delay(40);
          writeRegister(MPU_REG_PWR_MGMT1, 0x01);
          writeRegister(MPU_REG_GYRO_CFG, 0x18);
          writeRegister(MPU_REG_ACCEL_CFG, 0x18);
          writeRegister(MPU_REG_CONFIG, 0x04);
          writeRegister(MPU_REG_ACCEL_CFG2, 0x04);
          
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
          Serial.println(F("[HAL_IMU] MPU9250 RECOVERY SUCCESSFUL!"));
        }
      }
      vTaskDelay(pdMS_TO_TICKS(100));
    }

    vTaskDelay(pdMS_TO_TICKS(10));
#endif
  }
}