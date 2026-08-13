#pragma once
#include <Arduino.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <MPU9250.h>
#include <VL53L0X.h>
#include <PCF8574.h>

#include "config/global_config.h"
#include "config/robot_types.h"

extern SensorData   sensor;
extern RobotParams  params;
extern NewSensorIO  io_ext;
extern HealthStatus health;

extern float cf_yaw, cf_roll, cf_pitch;
extern RobotMode currentMode;
extern MenuState menuState;
extern int autoProgram;
extern bool robotRunning;

extern HardwareSerial MegaSerial;
extern LiquidCrystal_I2C lcd;
extern MPU9250 mpu;
extern VL53L0X vl53[4];
extern PCF8574 pcf1;
extern PCF8574 pcf2;

extern const uint8_t VL53_CHANNELS[4];

extern SemaphoreHandle_t i2cMutex;
extern SemaphoreHandle_t i2c1Mutex;
extern SemaphoreHandle_t sensorMutex;
extern SemaphoreHandle_t uartTxMutex;
extern portMUX_TYPE encoderMux;

extern int btnC1_target;
extern int btnC2_target;
extern int btnC3_target;
extern int btnC4_target;
extern int activeCompProgram;
extern int primedTarget;
extern int currentPressedBtn;
extern volatile bool pendingSaveParams;
extern int ruloTestSpeed;

extern volatile bool pcf_btnStart;
extern volatile bool pcf_btnStop;
extern volatile bool pcf_btnC1;
extern volatile bool pcf_btnC2;
extern volatile bool pcf_btnC3;
extern volatile bool pcf_btnC4;

extern volatile int  menuDelta;
extern volatile bool menuShortPressFlag;
extern volatile bool menuLongPressFlag;
extern bool btnShortPress;
extern bool btnLongPress;

extern TestStepConfig chuanSteps[18];
extern TestStepConfig danhNhanhSteps[16];
extern TestStepConfig khoiDongSteps[10];

void sendToMega(String cmd);
void cmdMove(int vx, int vy, int w);
void cmdBrake();
void cmdStop();
void resetIMUToZero();
void saveParams();
void loadParams();
void parseUsbSerialCommand(String cmd);

void setRelay(int channel, bool state);
void setServo(int channel, int angle);
void setRuloSpeed(int speed);
void resetDispensedBallCount();

void nav_followLine(int speed);
void nav_setYawRef(float targetYaw);

void lcdLine(int row, String s);
String formatLcdLine(String itemText, bool isSelected, int maxWidth);