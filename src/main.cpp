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

#include "config/robot_types.h"
#include "config/global_sync.h"
#include "NavMap.h"

#include "hal/IMU_Manager.h"
#include "hal/ToF_Manager.h"
#include "hal/IO_Expander.h"
#include "hal/KY040_Encoder.h"
#include "hal/UART_Bridge.h"

#include "control/Kinematics.h"
#include "control/Motor_PID.h"
#include "ui/LCD_Menu.h"
#include "ui/Telemetry.h"
#include "behavior/Auton_Manager.h"
#include "behavior/Auto_PID_Tune.h"

SensorData  sensor;
RobotParams params;
NewSensorIO io_ext;
HealthStatus health;
float       cf_yaw = 0.0f;
float       cf_roll = 0.0f;
float       cf_pitch = 0.0f;

// TỌA ĐỘ BẮT ĐẦU MẶC ĐỊNH: Ô ĐỎ XUẤT PHÁT PHÍA DƯỚI (X = 1600mm, Y = 7400mm)
float phys_x = 1600.0f;
float phys_y = 7400.0f;

RobotMode   currentMode = MODE_IDLE;
MenuState   menuState = MENU_MAIN;
int         autoProgram = 0;
bool        robotRunning = false;
volatile bool preciseMoveActive = false;

TurnController turnCtrl;
NavNode navNodes[MAX_NODES];
uint8_t navNodeCount = 0;

TaskHandle_t EncoderTaskHandle      = NULL;
TaskHandle_t MenuTaskHandle         = NULL;
TaskHandle_t LCDTaskHandle          = NULL;
TaskHandle_t PCF8574_TaskHandle     = NULL;
TaskHandle_t MPU_TaskHandle         = NULL;
TaskHandle_t VL53_F_TaskHandle      = NULL;
TaskHandle_t VL53_B_TaskHandle      = NULL;
TaskHandle_t VL53_L_TaskHandle      = NULL;
TaskHandle_t VL53_R_TaskHandle      = NULL;
TaskHandle_t UART_TaskHandle        = NULL;
TaskHandle_t HealthTaskHandle       = NULL;
TaskHandle_t AutoTaskHandle         = NULL;
TaskHandle_t MotorControlTaskHandle = NULL;
TaskHandle_t TelemetryTaskHandle    = NULL;

SemaphoreHandle_t i2cMutex     = NULL; 
SemaphoreHandle_t i2c1Mutex    = NULL; 
SemaphoreHandle_t sensorMutex  = NULL; 
SemaphoreHandle_t menuMutex    = NULL; 
SemaphoreHandle_t uartTxMutex  = NULL; 
SemaphoreHandle_t pcfSemaphore = NULL; 

portMUX_TYPE encoderMux = portMUX_INITIALIZER_UNLOCKED;

float targetFL = 0, targetFR = 0, targetRL = 0, targetRR = 0;
float targetFL_cms = 0, targetFR_cms = 0, targetRL_cms = 0, targetRR_cms = 0;
long  targetEncFL = 0, targetEncFR = 0, targetEncRL = 0, targetEncRR = 0;
float errSumFL = 0, errSumFR = 0, errSumRL = 0, errSumRR = 0;

bool posCtrlActiveFL = false;
bool posCtrlActiveFR = false;
bool posCtrlActiveRL = false;
bool posCtrlActiveRR = false;

const float PPR = 614.4f;             
const float WHEEL_CIRCUMFERENCE = 30.1592f; 
const float CMS_TO_RPM_FACTOR = 60.0f / WHEEL_CIRCUMFERENCE; 
const float ENC_DIR[4] = {1.0f, -1.0f, 1.0f, -1.0f}; 
const int   MOTOR_DEADBAND_FF = 42; 
const float K_pos = 0.45f;

const uint8_t VL53_CHANNELS[4] = {TCA_CH_VL53_F, TCA_CH_VL53_B, TCA_CH_VL53_L, TCA_CH_VL53_R};

int btnC1_target = 0;
int btnC2_target = 8;
int btnC3_target = 9;
int btnC4_target = 10; 
int activeCompProgram = 0;
int primedTarget = -1;
int currentPressedBtn = 0;
int ruloTestSpeed = 120; 

// Định nghĩa thực tế cho mảng 19 bước cấu hình Test 2
TestStepConfig test2Steps[19] = {
  {30, 3.0f},  // Step 1
  {35, 4.0f},  // Step 2
  {30, 2.5f},  // Step 3
  {30, 5.0f},  // Step 4
  {25, 3.0f},  // Step 5
  {25, 3.0f},  // Step 6
  {30, 5.0f},  // Step 7
  {30, 5.0f},  // Step 8
  {25, 3.0f},  // Step 9
  {30, 3.5f},  // Step 10
  {30, 4.0f},  // Step 11
  {30, 5.0f},  // Step 12
  {30, 5.0f},  // Step 13
  {25, 3.0f},  // Step 14
  {30, 5.0f},  // Step 15
  {25, 3.0f},  // Step 16
  {25, 3.0f},  // Step 17
  {25, 3.0f},  // Step 18
  {30, 4.0f}   // Step 19
};

CalibState calibState = CALIB_IDLE;
unsigned long calibStartMs = 0;
int calibWhiteAvg = 0;
int calibBlackAvg = 0;
CalibStep calibLineStep = CALIB_STEP_NONE;

volatile bool pcf_btnStart = false;
volatile bool pcf_btnStop  = false;
volatile bool pcf_btnC1    = false;
volatile bool pcf_btnC2    = false;
volatile bool pcf_btnC3    = false;
volatile bool pcf_btnC4    = false; 

volatile int  menuDelta          = 0;
volatile bool menuShortPressFlag = false;
volatile bool menuLongPressFlag  = false;
bool btnShortPress               = false;
bool btnLongPress                = false;

HardwareSerial MegaSerial(2);
LiquidCrystal_I2C lcd(0x27, 20, 4);
MPU9250 mpu;
VL53L0X vl53[4];
PCF8574 pcf1(0x20, &Wire1);
PCF8574 pcf2(0x21, &Wire1);
Preferences prefs;
volatile bool pendingSaveParams = false;

void HealthTask(void* pv);
void AutoTask(void* pv);

void IRAM_ATTR pcfISR() {
  BaseType_t xHigherPriorityTaskWoken = pdFALSE;
  xSemaphoreGiveFromISR(pcfSemaphore, &xHigherPriorityTaskWoken);
  if (xHigherPriorityTaskWoken) {
    portYIELD_FROM_ISR();
  }
}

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
  prefs.putInt("whtCal", params.whiteCalib);
  prefs.putInt("blkCal", params.blackCalib);
  
  prefs.putInt("btnC1", btnC1_target);
  prefs.putInt("btnC2", btnC2_target);
  prefs.putInt("btnC3", btnC3_target);
  prefs.putInt("btnC4", btnC4_target);

  prefs.putUInt("sPoleDist", params.stopPoleDist);
  prefs.putUInt("sRecvDist", params.stopReceiveDist);
  prefs.putUInt("bKeepDist", params.bucKeepDist);
  prefs.putUInt("recvTime",  params.receiveTimeSec);
  prefs.putInt("ruloSpd",   params.ruloSpeed);
  prefs.putUInt("strTime",   params.straightTimeSec);

  // Lưu thông số Tốc độ & Thời gian cho 19 Step của Test 2
  for (int i = 0; i < 19; i++) {
    char kSpd[10], kTime[10];
    snprintf(kSpd, sizeof(kSpd), "t2s%d", i);
    snprintf(kTime, sizeof(kTime), "t2t%d", i);
    prefs.putInt(kSpd, test2Steps[i].speed);
    prefs.putFloat(kTime, test2Steps[i].timeSec);
  }

  prefs.end();
  Serial.println("[NVS_FLASH] Saved 16 parameters + 19 Test2 Steps successfully!");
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
  params.whiteCalib = prefs.getInt("whtCal", 100);
  params.blackCalib = prefs.getInt("blkCal", 900);
  params.lineThresh = (params.whiteCalib + params.blackCalib) / 2;

  btnC1_target = prefs.getInt("btnC1", 0);
  btnC2_target = prefs.getInt("btnC2", 8);
  btnC3_target = prefs.getInt("btnC3", 9);
  btnC4_target = prefs.getInt("btnC4", 10);

  params.stopPoleDist   = prefs.getUInt("sPoleDist", 80);
  params.stopReceiveDist= prefs.getUInt("sRecvDist", 150);
  params.bucKeepDist    = prefs.getUInt("bKeepDist", 150);
  params.receiveTimeSec = prefs.getUInt("recvTime", 10);
  params.ruloSpeed      = prefs.getInt("ruloSpd", 30);
  params.straightTimeSec= prefs.getUInt("strTime", 5);

  // Đọc lại thông số 19 Step từ NVS Flash
  for (int i = 0; i < 19; i++) {
    char kSpd[10], kTime[10];
    snprintf(kSpd, sizeof(kSpd), "t2s%d", i);
    snprintf(kTime, sizeof(kTime), "t2t%d", i);
    test2Steps[i].speed   = prefs.getInt(kSpd, test2Steps[i].speed);
    test2Steps[i].timeSec = prefs.getFloat(kTime, test2Steps[i].timeSec);
  }

  prefs.end();
}

void sendToMega(String cmd) {
  if (xSemaphoreTake(uartTxMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
    MegaSerial.println(cmd);
    xSemaphoreGive(uartTxMutex);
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

void clearPreciseMove() {
  if (xSemaphoreTake(sensorMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
    posCtrlActiveFL = false; posCtrlActiveFR = false;
    posCtrlActiveRL = false; posCtrlActiveRR = false;
    preciseMoveActive = false;
    targetFL = 0; targetFR = 0; targetRL = 0; targetRR = 0;
    errSumFL = 0; errSumFR = 0; errSumRL = 0; errSumRR = 0;
    xSemaphoreGive(sensorMutex);
  }
}

void cmdStop() {
  clearPreciseMove();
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

    // Reset tọa độ về chính giữa ô vuông ĐỎ xuất phát phía DƯỚI (1600mm, 7400mm)
    phys_x = 1600.0f;
    phys_y = 7400.0f;

    xSemaphoreGive(sensorMutex);
    Serial.println("[START_POSE] Red Starting Box pose set: X=1600, Y=7400, Yaw=0.0°");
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
  else if (raw.startsWith("$CAL_WHITE,")) {
    calibWhiteAvg = raw.substring(11).toInt();
    params.whiteCalib = calibWhiteAvg;
    params.lineThresh = (params.whiteCalib + params.blackCalib) / 2;
    sendToMega("$SET_LINE,0,0," + String(params.lineThresh));
    if (calibLineStep == CALIB_STEP_WAIT_WHITE) {
      calibLineStep = CALIB_STEP_SHOW_WHITE;
    }
  }
  else if (raw.startsWith("$CAL_BLACK,")) {
    calibBlackAvg = raw.substring(11).toInt();
    params.blackCalib = calibBlackAvg;
    params.lineThresh = (params.whiteCalib + params.blackCalib) / 2;
    sendToMega("$SET_LINE,0,0," + String(params.lineThresh));
    if (calibLineStep == CALIB_STEP_WAIT_BLACK) {
      calibLineStep = CALIB_STEP_SHOW_BLACK;
    }
  }
}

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

  xTaskCreatePinnedToCore(encoder_task,     "EncoderTask", 2048, NULL, 5, &EncoderTaskHandle, 0);
  xTaskCreatePinnedToCore(MenuTask,         "MenuTask",    4096, NULL, 3, &MenuTaskHandle,    0);
  xTaskCreatePinnedToCore(LCDTask,          "LCDTask",     4096, NULL, 2, &LCDTaskHandle,     0);
  xTaskCreatePinnedToCore(io_expander_task, "PCF_Task",    4096, NULL, 4, &PCF8574_TaskHandle, 0); 
  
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

  Serial.println("[ESP32] System setup complete! Red Box Start Pose initialized.");
}

void loop() {
  vTaskDelay(pdMS_TO_TICKS(1000));
}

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
        setRuloSpeed(0);
        robotRunning = false;
        currentMode  = MODE_IDLE;
        Serial.println("[SAFETY_LOCK] MEGA TIMEOUT -> EMERGENCY STOP");
      }
    }
    vTaskDelay(pdMS_TO_TICKS(200));
  }
}

void AutoTask(void* pv) {
  while(true) {
    if (menuState == MENU_COMP || comp_isActive()) {
      comp_update();
    } else if(calib_isActive()) {          
      calib_update();
    } else if(currentMode == MODE_AUTO && robotRunning) {
      // Bảo vệ phanh khẩn cấp chỉ áp dụng khi chạy chế độ Auto thông thường (không áp dụng cho Auton Task)
      if (sensor.dist[0] > 0 && sensor.dist[0] < params.obstacleThresh) {
        cmdBrake();
        setRuloSpeed(0);
        robotRunning = false;
        currentMode = MODE_IDLE;
        Serial.printf("[WALL_SAFETY_BRAKE] Front laser detected wall at %d mm (< %d mm threshold)! BRAKING.\n", sensor.dist[0], params.obstacleThresh);
      } else if (millis() - health.lastLineRx > 300) {
        cmdBrake();
        setRuloSpeed(0);
        robotRunning = false;
        currentMode = MODE_IDLE;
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