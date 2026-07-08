#include <Arduino.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <MPU9250.h>
#include <VL53L0X.h>
#include <PCF8574.h>     
#include <ArduinoJson.h> 
#include <Preferences.h>

#include "soc/soc.h"
#include "soc/rtc_cntl_reg.h"

// --- KHAI BÁO KIỂU DỮ LIỆU & ĐỒNG BỘ TOÀN CỤC ---
#include "config/robot_types.h"
#include "config/global_sync.h"
#include "NavMap.h"

// --- LỚP TRỪU TƯỢNG PHẦN CỨNG (HAL) ---
#include "hal/IMU_Manager.h"
#include "hal/ToF_Manager.h"
#include "hal/IO_Expander.h"
#include "hal/KY040_Encoder.h"
#include "hal/UART_Bridge.h"

// --- LỚP ĐIỀU KHIỂN & GIAO DIỆN (CONTROL & UI) ---
#include "control/Kinematics.h"
#include "control/Motor_PID.h"
#include "ui/LCD_Menu.h"
#include "ui/Telemetry.h"
#include "behavior/Auton_Manager.h"
#include "behavior/Auto_PID_Tune.h"

// ============================================================
//  ĐỊNH NGHĨA VẬT LÝ BIẾN TOÀN CỤC (ALLOCATION - DUY NHẤT TẠI ĐÂY)
// ============================================================
SensorData  sensor;
RobotParams params;
NewSensorIO io_ext;
HealthStatus health;
float       cf_yaw = 0.0f;
float       cf_roll = 0.0f;
float       cf_pitch = 0.0f;

RobotMode   currentMode = MODE_IDLE;
MenuState   menuState = MENU_MAIN;
int         autoProgram = 0;
bool        robotRunning = false;
volatile bool preciseMoveActive = false;
TurnController turnCtrl; // KHÔI PHỤC: Đối tượng kiểm soát quay xe bằng Gyroscope

// --- KHÓA ĐỒNG BỘ FREERTOS (MUTEX & SEMAPHORE) ---
SemaphoreHandle_t i2cMutex     = NULL; // Bảo vệ bus I2C0 (LCD, TCA)
SemaphoreHandle_t i2c1Mutex    = NULL; // Bảo vệ bus I2C1 (MPU, PCF)
SemaphoreHandle_t sensorMutex  = NULL; // Bảo vệ cấu trúc dữ liệu SensorData
SemaphoreHandle_t menuMutex    = NULL; // Bảo vệ trạng thái menu LCD
SemaphoreHandle_t uartTxMutex  = NULL; // Bảo vệ luồng phát UART xuống Mega
SemaphoreHandle_t pcfSemaphore = NULL; // Semaphore kích hoạt ngắt PCF8574

// Khóa ngắt Spinlock bảo vệ bộ quay vô cấp KY-040 liên nhân
portMUX_TYPE encoderMux = portMUX_INITIALIZER_UNLOCKED;

// --- ĐIỀU PHỐI ĐỘNG CƠ & VỊ TRÍ CHẠY VÒNG KÍN ---
float targetFL = 0, targetFR = 0, targetRL = 0, targetRR = 0;
float targetFL_cms = 0, targetFR_cms = 0, targetRL_cms = 0, targetRR_cms = 0;
long  targetEncFL = 0, targetEncFR = 0, targetEncRL = 0, targetEncRR = 0;
float errSumFL = 0, errSumFR = 0, errSumRL = 0, errSumRR = 0;

bool posCtrlActiveFL = false;
bool posCtrlActiveFR = false;
bool posCtrlActiveRL = false;
bool posCtrlActiveRR = false;

// ============================================================
//  CẤP PHÁT BỘ NHỚ VẬT LÝ CHO CÁC HẰNG SỐ CƠ HỌC & ĐỘNG HỌC
// ============================================================
const float PPR = 614.4f;             
const float WHEEL_CIRCUMFERENCE = 30.1592f; 
const float CMS_TO_RPM_FACTOR = 60.0f / WHEEL_CIRCUMFERENCE; 
const float ENC_DIR[4] = {1.0f, -1.0f, 1.0f, -1.0f}; 
const int   MOTOR_DEADBAND_FF = 42; 
const float K_pos = 0.45f;

// ============================================================
//  ĐỊNH NGHĨA VẬT LÝ CHO CÁC ĐỐI TƯỢNG ĐA NHIỆM TASK HANDLES
// ============================================================
TaskHandle_t EncoderTaskHandle   = NULL;
TaskHandle_t MenuTaskHandle      = NULL;
TaskHandle_t LCDTaskHandle       = NULL;
TaskHandle_t MPU_TaskHandle      = NULL;
TaskHandle_t VL53_F_TaskHandle   = NULL;
TaskHandle_t VL53_B_TaskHandle   = NULL;
TaskHandle_t VL53_L_TaskHandle   = NULL;
TaskHandle_t VL53_R_TaskHandle   = NULL;
TaskHandle_t UART_TaskHandle     = NULL;
TaskHandle_t HealthTaskHandle    = NULL;
TaskHandle_t AutoTaskHandle      = NULL;
TaskHandle_t MotorControlTaskHandle = NULL;
TaskHandle_t TelemetryTaskHandle = NULL;
TaskHandle_t PCF8574_TaskHandle  = NULL;

// --- ĐIỀU PHỐI PHÍM TẮT & CHƯƠNG TRÌNH THI ĐẤU ---
int btnC1_target = 0;
int btnC2_target = 8;
int btnC3_target = 9;
int activeCompProgram = 0;
int primedTarget = -1;
int currentPressedBtn = 0;

// --- ĐIỀU PHỐI HIỆU CHUẨN TỰ ĐỘNG PID GIMBAL SHAKE ---
CalibState calibState = CALIB_IDLE;
unsigned long calibStartMs = 0;
int calibWhiteAvg = 0;
int calibBlackAvg = 0;
CalibStep calibLineStep = CALIB_STEP_NONE;

// --- TRẠNG THÁI PHÍM NHẤN CẢM BIẾN TIỆM CẬN PCF ---
volatile bool pcf_btnStart = false;
volatile bool pcf_btnStop  = false;
volatile bool pcf_btnC1    = false;
volatile bool pcf_btnC2    = false;
volatile bool pcf_btnC3    = false;

// --- BIẾN XOAY MENU ĐỒNG BỘ SỬ CHIA SẺ NGOÀI ---
volatile int  menuDelta          = 0;
volatile bool menuShortPressFlag = false;
volatile bool menuLongPressFlag  = false;
bool btnShortPress               = false;
bool btnLongPress                = false;

// --- ĐỐI TƯỢNG ĐIỀU KHIỂN PHẦN CỨNG VÀ KÊNH CHIA TCA ---
HardwareSerial MegaSerial(2);
LiquidCrystal_I2C lcd(0x27, 20, 4);
MPU9250 mpu;
VL53L0X vl53[4];
const uint8_t VL53_CHANNELS[4] = {TCA_CH_VL53_F, TCA_CH_VL53_B, TCA_CH_VL53_L, TCA_CH_VL53_R};

PCF8574 pcf1(0x20, &Wire1);
PCF8574 pcf2(0x21, &Wire1);
Preferences prefs;
volatile bool pendingSaveParams = false;

// --- KHAI BÁO CÁC TÁC VỤ RTOS NỘI BỘ VÀ NGOÀI ---
void HealthTask(void* pv);
void AutoTask(void* pv);

void IRAM_ATTR pcfISR() {
  BaseType_t xHigherPriorityTaskWoken = pdFALSE;
  xSemaphoreGiveFromISR(pcfSemaphore, &xHigherPriorityTaskWoken);
  if (xHigherPriorityTaskWoken) {
    portYIELD_FROM_ISR();
  }
}

// ============================================================
//  HÀM HELPER LƯU TRỮ VÀ KHỞI TẠO NVS FLASH PREFERENCES
// ============================================================
void saveParams() {
  prefs.begin("robot_cfg", false);
  prefs.putFloat("kp", params.kp);
  prefs.putFloat("ki", params.ki);
  prefs.putFloat("kd", params.kd);
  prefs.putFloat("lkp", params.lineKp);
  prefs.putFloat("lkd", params.lineKd);
  prefs.putInt("baseSpd", params.baseSpeed);
  prefs.putInt("maxSpd", params.maxSpeed);
  prefs.putUInt("obsThr", params.obstacleThresh);
  prefs.putUInt("lineThr", params.lineThresh);
  prefs.putFloat("yawOff", params.yawOffset);
  prefs.putFloat("rollOff", params.rollOffset);
  prefs.putFloat("pitchOff", params.pitchOffset);
  prefs.putInt("blkCal", params.blackCalib);
  prefs.putInt("btnC1", btnC1_target);
  prefs.putInt("btnC2", btnC2_target);
  prefs.putInt("btnC3", btnC3_target);
  prefs.end();
  Serial.println("[NVS_FLASH] All parameters and shortcuts saved successfully!");
}

void loadParams() {
  prefs.begin("robot_cfg", true);
  params.kp = prefs.getFloat("kp", 1.0f); 
  params.ki = prefs.getFloat("ki", 0.08f); 
  params.kd = prefs.getFloat("kd", 0.0f);
  params.lineKp = prefs.getFloat("lkp", 0.8f);
  params.lineKd = prefs.getFloat("lkd", 0.2f);
  params.baseSpeed = prefs.getInt("baseSpd", 15); 
  params.maxSpeed = prefs.getInt("maxSpd", 25);  
  params.obstacleThresh = prefs.getUInt("obsThr", 200);
  params.lineThresh = prefs.getUInt("lineThr", 500);
  params.yawOffset = prefs.getFloat("yawOff", 0.0f);
  params.rollOffset = prefs.getFloat("rollOff", 0.0f);
  
  // FIX CHÍ MẠNG: Khôi phục nạp pitchOffset từ Flash tránh mất mốc cân bằng khi reset nguồn!
  params.pitchOffset = prefs.getFloat("pitchOff", 0.0f);
  
  params.blackCalib = prefs.getInt("blkCal", 0);
  btnC1_target = prefs.getInt("btnC1", 0);
  btnC2_target = prefs.getInt("btnC2", 8);
  btnC3_target = prefs.getInt("btnC3", 9);
  prefs.end();
}

// ============================================================
//  HÀM CHUYỂN ĐỘNG TOÀN CỤC CHUẨN KIẾN TRÚC
// ============================================================
void sendToMega(String cmd) {
  if (xSemaphoreTake(uartTxMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
    MegaSerial.println(cmd);
    xSemaphoreGive(uartTxMutex);
  }
}

void cmdStop() {
  targetFL = 0; targetFR = 0; targetRL = 0; targetRR = 0;
  errSumFL = 0; errSumFR = 0; errSumRL = 0; errSumRR = 0;
  preciseMoveActive = false;
  sendToMega("$STOP");
}

void cmdBrake() { cmdStop(); }

void cmdMove(int vx, int vy, int w) {
  targetFL_cms = (float)(vy + vx - w);
  targetFR_cms = (float)(vy - vx + w);
  targetRL_cms = (float)(vy - vx - w);
  targetRR_cms = (float)(vy + vx + w);

  targetFL = targetFL_cms * CMS_TO_RPM_FACTOR;
  targetFR = targetFR_cms * CMS_TO_RPM_FACTOR;
  targetRL = targetRL_cms * CMS_TO_RPM_FACTOR;
  targetRR = targetRR_cms * CMS_TO_RPM_FACTOR;
}

void cmdRotW_Onboard(float rotFL, float rotFR, float rotRL, float rotRR) {
  if (xSemaphoreTake(sensorMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
    posCtrlActiveFL = (abs(rotFL) > 0.01);
    posCtrlActiveFR = (abs(rotFR) > 0.01);
    posCtrlActiveRL = (abs(rotRL) > 0.01);
    posCtrlActiveRR = (abs(rotRR) > 0.01);

    if (posCtrlActiveFL) targetEncFL = sensor.enc[0] + (rotFL * PPR);
    if (posCtrlActiveFR) targetEncFR = sensor.enc[1] + (rotFR * PPR);
    if (posCtrlActiveRL) targetEncRL = sensor.enc[2] + (rotRL * PPR);
    if (posCtrlActiveRR) targetEncRR = sensor.enc[3] + (rotRR * PPR);

    preciseMoveActive = (posCtrlActiveFL || posCtrlActiveFR || posCtrlActiveRL || posCtrlActiveRR);
    xSemaphoreGive(sensorMutex);
  }
}

void resetIMUToZero() {
  if (xSemaphoreTake(sensorMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
    params.yawOffset   += sensor.yaw; 
    params.rollOffset  += sensor.roll;
    params.pitchOffset += sensor.pitch;
    
    sensor.yaw   = 0.0f;
    sensor.roll  = 0.0f;
    sensor.pitch = 0.0f;
    xSemaphoreGive(sensorMutex);
  }
}

void parseMegaHighSpeedData(String raw) {
  if (raw.startsWith("$TELE,")) {
    raw = raw.substring(6);
    int pos = 0;
    long tempEnc[4] = {0};
    uint8_t tempLine[4] = {0};

    for (int i = 0; i < 4; i++) {
      int c = raw.indexOf(',', pos);
      tempEnc[i] = (c == -1) ? raw.substring(pos).toInt() : raw.substring(pos, c).toInt();
      pos = c + 1;
    }
    for (int i = 0; i < 4; i++) {
      int c = raw.indexOf(',', pos);
      tempLine[i] = (c == -1) ? raw.substring(pos).toInt() : raw.substring(pos, c).toInt();
      pos = c + 1;
    }

    static unsigned long lastTeleMs = 0;
    static long lastEnc[4] = {0};
    unsigned long now = millis();
    unsigned long dt = now - lastTeleMs;

    if (xSemaphoreTake(sensorMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
      for (int i = 0; i < 4; i++) {
        sensor.enc[i]  = tempEnc[i] * ENC_DIR[i];
        sensor.line[i] = tempLine[i];
      }

      if (dt > 0 && lastTeleMs > 0) {
        for (int i = 0; i < 4; i++) {
          long deltaEnc = (tempEnc[i] - lastEnc[i]) * ENC_DIR[i];
          sensor.speed[i] = (float)deltaEnc * 60000.0f / (dt * PPR);
        }
      }
      xSemaphoreGive(sensorMutex);
    }

    for (int i = 0; i < 4; i++) {
      lastEnc[i] = tempEnc[i];
    }
    lastTeleMs = now;

    health.lastMegaRx = millis();
    health.lastLineRx = millis();
    health.lastEncRx  = millis();
    health.megaOK     = true;
    health.lineOK     = true;
    health.encOK      = true;
  }
}

void tcaSelect(uint8_t ch) {
  static uint8_t cur = 255;
  if (cur == ch) return;
  Wire.beginTransmission(TCA_ADDR);
  Wire.write(1 << ch);
  Wire.endTransmission();
  cur = ch;
}

// ============================================================
//  HÀM SETUP KHỞI CHẠY CHÍNH (MAIN ENTRY POINT)
// ============================================================
void setup() {
  WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0); 

  Serial.begin(115200);
  MegaSerial.begin(MEGA_BAUD, SERIAL_8N1, MEGA_RX, MEGA_TX);

  loadParams();

  Wire.begin(SDA0_PIN, SCL0_PIN);
  Wire.setClock(400000);
  Wire.setTimeOut(3);

  i2cMutex     = xSemaphoreCreateMutex();
  i2c1Mutex    = xSemaphoreCreateMutex(); 
  sensorMutex  = xSemaphoreCreateMutex();
  menuMutex    = xSemaphoreCreateMutex();
  pcfSemaphore = xSemaphoreCreateBinary();
  uartTxMutex  = xSemaphoreCreateMutex(); 

  pinMode(PCF_INT_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(PCF_INT_PIN), pcfISR, FALLING);

  lcd.begin(); 
  lcd.backlight(); 
  lcd.clear();
  lcd.setCursor(2, 0); lcd.print("NQ central brain");
  lcd.setCursor(3, 1); lcd.print("ESP32 MASTER");
  
  health.mpuOK = imu_init(); 
  tof_init();
  io_expander_init();

  if (health.mpuOK) {
    delay(200); 
    resetIMUToZero();
  }
  lcd.clear();

  // ---- ĐĂNG KÝ TÁC VỤ RTOS LÊN NHÂN 0 (CORE 0) ----
  xTaskCreatePinnedToCore(encoder_task,     "EncoderTask", 2048, NULL, 5, &EncoderTaskHandle, 0);
  xTaskCreatePinnedToCore(MenuTask,         "MenuTask",    4096, NULL, 3, &MenuTaskHandle,    0);
  xTaskCreatePinnedToCore(LCDTask,          "LCDTask",     4096, NULL, 2, &LCDTaskHandle,     0);
  xTaskCreatePinnedToCore(io_expander_task, "PCF_Task",    4096, NULL, 4, &PCF8574_TaskHandle, 0); 
  
  // ---- ĐĂNG KÝ TÁC VỤ RTOS LÊN NHÂN 1 (CORE 1) ----
  xTaskCreatePinnedToCore(imu_read_task,    "MPU_Task",    4096, NULL, 4, &MPU_TaskHandle,    1); 
  xTaskCreatePinnedToCore(tof_read_f_task,  "VL53_F",      3072, NULL, 3, &VL53_F_TaskHandle, 1);
  xTaskCreatePinnedToCore(tof_read_b_task,  "VL53_B",      3072, NULL, 3, &VL53_B_TaskHandle, 1);
  xTaskCreatePinnedToCore(tof_read_l_task,  "VL53_L",      3072, NULL, 3, &VL53_L_TaskHandle, 1);
  xTaskCreatePinnedToCore(tof_read_r_task,  "VL53_R",      3072, NULL, 3, &VL53_R_TaskHandle, 1);
  xTaskCreatePinnedToCore(uart_task,        "UART_Task",   4096, NULL, 4, &UART_TaskHandle,   1);
  xTaskCreatePinnedToCore(HealthTask,       "HealthTask",  2048, NULL, 2, &HealthTaskHandle,  1);
  xTaskCreatePinnedToCore(AutoTask,         "AutoTask",    6144, NULL, 3, &AutoTaskHandle,    1); 
  xTaskCreatePinnedToCore(motor_control_task, "MotorPI_Task", 4096, NULL, 5, &MotorControlTaskHandle, 1);
  xTaskCreatePinnedToCore(telemetry_send_task, "Serial_Task", 6144, NULL, 3, &TelemetryTaskHandle, 1); 

  Serial.println("[ESP32] Core Central Initialization completed!");
}

void loop() {
  vTaskDelay(pdMS_TO_TICKS(1000));
}

// ============================================================
//  TÁC VỤ GIÁM SÁT SỨC KHỎE LINH KIỆN (HEALTH MONITOR)
// ============================================================
void HealthTask(void* pv) {
  while(true) {
    unsigned long now = millis();
    if (xSemaphoreTake(i2cMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
      Wire.beginTransmission(TCA_ADDR);
      health.tcaOK = (Wire.endTransmission() == 0);
      xSemaphoreGive(i2cMutex);
    }

    if(health.megaOK && (now - health.lastMegaRx > MEGA_TIMEOUT_MS)) {
      health.megaOK = false;
      if(currentMode != MODE_IDLE) {
        cmdBrake();
        robotRunning = false;
        currentMode  = MODE_IDLE;
        Serial.println("[SAFETY_LOCK] MEGA TIMEOUT -> EMERGENCY STOP TRIGGERED");
      }
    }
    vTaskDelay(pdMS_TO_TICKS(200));
  }
}

// ============================================================
//  TÁC VỤ QUẢN LÝ TIẾN TRÌNH TỰ HÀNH & THI ĐẤU
// ============================================================
void AutoTask(void* pv) {
  while(true) {
    if (menuState == MENU_COMP) {
      comp_update();
    } else if(comp_isActive()) {
      comp_update();
    } else if(calib_isActive()) {          
      calib_update();
    } else if(currentMode == MODE_AUTO && robotRunning) {
      if (millis() - health.lastLineRx > 300) {
        cmdBrake();
        robotRunning = false;
        currentMode = MODE_IDLE;
        Serial.println("[SAFETY_LOCK] Line telemetry timeout > 300ms! Halting.");
      } else {
        switch(autoProgram){
          case 0: runLineFollowing(); break;
          case 1: runObstacle(); break;
          case 2:
            runLineFollowing();
            int speed = constrain(params.baseSpeed, 0, params.maxSpeed);
            int sideSpeed = constrain((int)(speed * 0.7f), 0, params.maxSpeed);
            int backSpeed = constrain((int)(-speed * 0.5f), -params.maxSpeed, 0);
            if(sensor.dist[0] < params.obstacleThresh) cmdMove(sideSpeed, backSpeed, 0);
            break;
        }
      }
    }
    vTaskDelay(pdMS_TO_TICKS(30));
  }
}
