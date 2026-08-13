#include <Arduino.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <MPU9250.h>
#include <VL53L0X.h>
#include <PCF8574.h>

#include "config/global_config.h"
#include "config/robot_types.h"
#include "config/global_sync.h"
#include "hal/UART_Bridge.h"
#include "hal/Peripheral_Bridge.h"
#include "hal/IMU_Manager.h"
#include "hal/ToF_Manager.h"
#include "hal/IO_Expander.h"
#include "behavior/Auton_Manager.h"
#include "ui/LCD_Menu.h"

#include "soc/soc.h"
#include "soc/rtc_cntl_reg.h"

SensorData   sensor;
RobotParams  params;
NewSensorIO  io_ext;
HealthStatus health;

float cf_yaw = 0.0f, cf_roll = 0.0f, cf_pitch = 0.0f;
RobotMode currentMode = MODE_IDLE;
MenuState menuState   = MENU_MAIN;
int autoProgram       = 0;
bool robotRunning     = false;

const uint8_t VL53_CHANNELS[4] = {
  TCA_CH_VL53_F, TCA_CH_VL53_B, TCA_CH_VL53_L, TCA_CH_VL53_R
};

HardwareSerial MegaSerial(2);
LiquidCrystal_I2C lcd(LCD_I2C_ADDR, 20, 4);
MPU9250 mpu;
VL53L0X vl53[4];
PCF8574 pcf1(PCF1_I2C_ADDR, &Wire1);
PCF8574 pcf2(PCF2_I2C_ADDR, &Wire1);

SemaphoreHandle_t i2cMutex     = NULL;
SemaphoreHandle_t i2c1Mutex    = NULL;
SemaphoreHandle_t sensorMutex  = NULL;
SemaphoreHandle_t uartTxMutex  = NULL;
portMUX_TYPE encoderMux        = portMUX_INITIALIZER_UNLOCKED;

int btnC1_target = 0;
int btnC2_target = 8;
int btnC3_target = 9;
int btnC4_target = 10;
int activeCompProgram = 0;
int primedTarget = -1;
int currentPressedBtn = 0;
volatile bool pendingSaveParams = false;
int ruloTestSpeed = 0;

volatile bool pcf_btnStart = false;
volatile bool pcf_btnStop  = false;
volatile bool pcf_btnC1    = false;
volatile bool pcf_btnC2    = false;
volatile bool pcf_btnC3    = false;
volatile bool pcf_btnC4    = false;

volatile int  menuDelta          = 0;
volatile bool menuShortPressFlag = false;
volatile bool menuLongPressFlag  = false;
bool btnShortPress = false;
bool btnLongPress  = false;

TestStepConfig chuanSteps[18];
TestStepConfig danhNhanhSteps[16];
TestStepConfig khoiDongSteps[10];

void IRAM_ATTR isrRotaryEncoder() {
  static unsigned long lastEncMs = 0;
  unsigned long now = millis();
  
  if (now - lastEncMs < 12) return;

  if (digitalRead(ROTARY_ENC_A_PIN) == LOW) {
    bool bState = digitalRead(ROTARY_ENC_B_PIN);
    portENTER_CRITICAL_ISR(&encoderMux);
    if (bState == HIGH) {
      menuDelta += 1;
    } else {
      menuDelta -= 1;
    }
    portEXIT_CRITICAL_ISR(&encoderMux);
    lastEncMs = now;
  }
}

static unsigned long btnPressStartMs = 0;
static bool longPressHandled = false;

void checkEncoderButtonInstant() {
  bool btnState = digitalRead(ROTARY_ENC_BTN_PIN);
  unsigned long now = millis();

  if (btnState == LOW) {
    if (btnPressStartMs == 0) {
      btnPressStartMs = now;
      longPressHandled = false;
    } else if (!longPressHandled && (now - btnPressStartMs >= 450)) {
      menuLongPressFlag = true;
      longPressHandled = true;
    }
  } else {
    if (btnPressStartMs > 0) {
      unsigned long duration = now - btnPressStartMs;
      if (!longPressHandled && duration >= 30 && duration < 450) {
        menuShortPressFlag = true;
      }
      btnPressStartMs = 0;
      longPressHandled = false;
    }
  }
}

void cmdMove(int vx, int vy, int w) {
  int fl =  vy + vx + w;
  int fr =  vy - vx - w;
  int rl =  vy - vx + w;
  int rr =  vy + vx - w;

  fl = constrain(fl, -255, 255);
  fr = constrain(fr, -255, 255);
  rl = constrain(rl, -255, 255);
  rr = constrain(rr, -255, 255);

  char buf[48];
  snprintf(buf, sizeof(buf), "$PWM,%d,%d,%d,%d", fl, fr, rl, rr);
  sendToMega(String(buf));
}

void cmdBrake() { sendToMega("$BRAKE"); }
void cmdStop()  { sendToMega("$STOP"); }

void setup() {
  WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0);
  Serial.begin(115200);
  MegaSerial.begin(MEGA_BAUDRATE, SERIAL_8N1, MEGA_RX_PIN, MEGA_TX_PIN);

  i2cMutex    = xSemaphoreCreateMutex();
  i2c1Mutex   = xSemaphoreCreateMutex();
  sensorMutex = xSemaphoreCreateMutex();
  uartTxMutex = xSemaphoreCreateMutex();

  // I2C0 initialized at 100kHz for reliable long wire transmission & TCA multiplexing
  Wire.begin(I2C0_SDA_PIN, I2C0_SCL_PIN, 100000);
  Wire1.begin(I2C1_SDA_PIN, I2C1_SCL_PIN, 100000);

  lcd.begin();
  lcd.backlight();
  lcd.setCursor(0, 0); lcd.print("== ESP32 MASTER ==");
  lcd.setCursor(0, 1); lcd.print("Clean Core Init...");

  loadParams();
  imu_init();
  tof_init();
  io_expander_init();

  pinMode(ROTARY_ENC_A_PIN, INPUT_PULLUP);
  pinMode(ROTARY_ENC_B_PIN, INPUT_PULLUP);
  pinMode(ROTARY_ENC_BTN_PIN, INPUT_PULLUP);

  attachInterrupt(digitalPinToInterrupt(ROTARY_ENC_A_PIN), isrRotaryEncoder, FALLING);

  xTaskCreatePinnedToCore(imu_read_task,   "TaskIMU",  4096, NULL, 4, NULL, 1);
  xTaskCreatePinnedToCore(tof_read_task,   "TaskToF",  4096, NULL, 2, NULL, 1);
  xTaskCreatePinnedToCore(io_expander_task,"TaskIO",   4096, NULL, 3, NULL, 1);
  xTaskCreatePinnedToCore(uart_task,       "TaskUART", 4096, NULL, 3, NULL, 1);
  xTaskCreatePinnedToCore(MenuTask,        "TaskMenu", 4096, NULL, 2, NULL, 0);
  xTaskCreatePinnedToCore(LCDTask,         "TaskLCD",  4096, NULL, 1, NULL, 0);

  Serial.println("[ESP32] Core System fully initialized and online.");
}

void loop() {
  checkEncoderButtonInstant();
  comp_update();
  if (Serial.available() > 0) {
    String cmd = Serial.readStringUntil('\n');
    parseUsbSerialCommand(cmd);
  }
  vTaskDelay(pdMS_TO_TICKS(10));
}