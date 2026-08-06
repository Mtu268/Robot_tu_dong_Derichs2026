#pragma once
#include <Arduino.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <MPU9250.h>
#include <VL53L0X.h>
#include <PCF8574.h>
#include "config/robot_types.h"

#define ENC_A            18
#define ENC_B            19
#define ENC_BTN          23

#define MEGA_RX          16
#define MEGA_TX          17
#define MEGA_BAUD        115200
#define MEGA_TIMEOUT_MS  500

#define SDA0_PIN         21
#define SCL0_PIN         22

#define SDA1_PIN         32
#define SCL1_PIN         33

#define PCF_INT_PIN      14

#define TCA_ADDR         0x70

#define TCA_CH_VL53_F    6
#define TCA_CH_VL53_B    5
#define TCA_CH_VL53_L    4
#define TCA_CH_VL53_R    3

#define BALL_RECEIVE_PIN 35
#define POLE_CHECK_PIN   36

extern HardwareSerial MegaSerial;
extern LiquidCrystal_I2C lcd;
extern MPU9250 mpu;
extern VL53L0X vl53[4];
extern PCF8574 pcf1;
extern PCF8574 pcf2;
extern const uint8_t VL53_CHANNELS[4];

extern const float PPR;
extern const float WHEEL_CIRCUMFERENCE;
extern const float CMS_TO_RPM_FACTOR;
extern const float ENC_DIR[4];
extern const int   MOTOR_DEADBAND_FF;
extern const float K_pos;

extern float phys_x;
extern float phys_y;

extern SensorData   sensor;
extern RobotParams  params;
extern NewSensorIO  io_ext;
extern HealthStatus health;
extern float        cf_yaw;
extern float        cf_roll;
extern float        cf_pitch;

extern CalibState    calibState;
extern unsigned long calibStartMs;
extern int           calibWhiteAvg;
extern int           calibBlackAvg;
extern CalibStep     calibLineStep;

extern RobotMode   currentMode;
extern MenuState   menuState;
extern int         autoProgram;
extern bool        robotRunning;
extern volatile bool preciseMoveActive;

extern TaskHandle_t EncoderTaskHandle;
extern TaskHandle_t MenuTaskHandle;
extern TaskHandle_t LCDTaskHandle;
extern TaskHandle_t PCF8574_TaskHandle;
extern TaskHandle_t MPU_TaskHandle;
extern TaskHandle_t VL53_F_TaskHandle;
extern TaskHandle_t VL53_B_TaskHandle;
extern TaskHandle_t VL53_L_TaskHandle;
extern TaskHandle_t VL53_R_TaskHandle;
extern TaskHandle_t UART_TaskHandle;
extern TaskHandle_t HealthTaskHandle;
extern TaskHandle_t AutoTaskHandle;
extern TaskHandle_t MotorControlTaskHandle;
extern TaskHandle_t TelemetryTaskHandle;

extern SemaphoreHandle_t i2cMutex;      
extern SemaphoreHandle_t i2c1Mutex;     
extern SemaphoreHandle_t sensorMutex;   
extern SemaphoreHandle_t menuMutex;     
extern SemaphoreHandle_t uartTxMutex;   
extern SemaphoreHandle_t pcfSemaphore;  
extern portMUX_TYPE encoderMux;

extern float targetFL, targetFR, targetRL, targetRR;
extern float targetFL_cms, targetFR_cms, targetRL_cms, targetRR_cms;
extern long  targetEncFL, targetEncFR, targetEncRL, targetEncRR;
extern float errSumFL, errSumFR, errSumRL, errSumRR;

extern bool posCtrlActiveFL, posCtrlActiveFR, posCtrlActiveRL, posCtrlActiveRR;

#ifndef TOTAL_ASSIGNABLE
#define TOTAL_ASSIGNABLE 14
#endif

extern const char* assignableNames[TOTAL_ASSIGNABLE];
extern int btnC1_target;
extern int btnC2_target;
extern int btnC3_target;
extern int btnC4_target;
extern int activeCompProgram;
extern int primedTarget;
extern int currentPressedBtn;
extern volatile bool pendingSaveParams;
extern int ruloTestSpeed;

extern CompRuntime comp;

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

// Mảng 19 bước cấu hình cho chương trình Test 2
extern TestStepConfig test2Steps[19];

void cmdMove(int vx, int vy, int w);
void cmdBrake();
void cmdStop();
void cmdRotW_Onboard(float rotFL, float rotFR, float rotRL, float rotRR);
void clearPreciseMove();
void resetIMUToZero();
void saveParams();
void loadParams();
void sendToMega(String cmd);
void setRelay(int channel, bool state);
void setServo(int channel, int angle);
void setRuloSpeed(int speed);
void parseMegaHighSpeedData(String raw);
void tcaSelect(uint8_t ch);

bool imu_init();
void imu_read_task(void* pv);
void imu_reset_yaw();

bool tof_init();
void read_single_tof(int idx, uint8_t tcaCh);
bool io_expander_init();
void io_expander_task(void* pv);
void encoder_task(void* pv);
void uart_task(void* pv);

void motor_control_task(void* pv);
void telemetry_send_task(void* pv);

void lcdLine(int row, String s);
String formatLcdLine(String itemText, bool isSelected, int maxWidth);
void displayListMenu(const char** items, int count, int selected, const char* title);
void updateLCD();

void comp_prime_global(int button, int target);
void comp_start();
void comp_pause();
void comp_resume();
void comp_reset();
bool comp_isActive();
void comp_update();
void comp_updateLCD();

void runLineFollowing();
void runObstacle();
void nav_followLine(int speed);
void nav_setYawRef(float targetYaw);
bool junction_detect();

bool nav_move_to_virtual_node(float targetX_mm, float targetY_mm, int baseSpeed);

void setParamByIndex(int idx, float val);
float getParamByIndex(int idx);
void parseUsbSerialCommand(String cmd);