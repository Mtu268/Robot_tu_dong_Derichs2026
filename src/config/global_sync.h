#pragma once
#include <Arduino.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <MPU9250.h>
#include <VL53L0X.h>
#include <PCF8574.h>
#include "config/robot_types.h"

// ============================================================
//  CẤU HÌNH PHẦN CỨNG & CHÂN CẮM VẬT LÝ (HARDWARE PINOUT MAP)
// ============================================================
#define ENC_A            18
#define ENC_B            19
#define ENC_BTN          23

#define MEGA_RX          16
#define MEGA_TX          17
#define MEGA_BAUD        115200
#define MEGA_TIMEOUT_MS  500

// Cổng I2C_0 (Wire) dành cho TCA9548A và LCD
#define SDA0_PIN         21
#define SCL0_PIN         22

// Cổng I2C_1 (Wire1) dành cho IMU MPU9250 & PCF8574
#define SDA1_PIN         32
#define SCL1_PIN         33

// Chân ngắt vật lý từ mạch IO mở rộng PCF8574
#define PCF_INT_PIN      14

// Địa chỉ I2C của bộ chia kênh Multiplexer
#define TCA_ADDR         0x70

// Ánh xạ kênh vật lý ToF Laser trên bộ chia TCA9548A
#define TCA_CH_VL53_F    6
#define TCA_CH_VL53_B    5
#define TCA_CH_VL53_L    4
#define TCA_CH_VL53_R    3

// Chân cảm biến bóng & check Pole bổ trợ
#define BALL_RECEIVE_PIN 35
#define POLE_CHECK_PIN   36

// --- ĐỐI TƯỢNG PHẦN CỨNG TOÀN CỤC ---
extern HardwareSerial MegaSerial;
extern LiquidCrystal_I2C lcd;
extern MPU9250 mpu;
extern VL53L0X vl53[4];
extern PCF8574 pcf1;
extern PCF8574 pcf2;
extern const uint8_t VL53_CHANNELS[4];

// --- HẰNG SỐ CƠ KHÍ & ĐỘNG HỌC ---
extern const float PPR;
extern const float WHEEL_CIRCUMFERENCE;
extern const float CMS_TO_RPM_FACTOR;
extern const float ENC_DIR[4];
extern const int   MOTOR_DEADBAND_FF;
extern const float K_pos;

// --- DỮ LIỆU CẢM BIẾN VÀ THAM SỐ TOÀN CỤC ---
extern SensorData  sensor;
extern RobotParams params;
extern NewSensorIO io_ext;
extern HealthStatus health;
extern float       cf_yaw;
extern float       cf_roll;
extern float       cf_pitch;

// --- TRẠNG THÁI HOẠT ĐỘNG ---
extern RobotMode   currentMode;
extern MenuState   menuState;
extern int         autoProgram;
extern bool        robotRunning;
extern volatile bool preciseMoveActive;

// --- KHÓA ĐỒNG BỘ FREERTOS (MUTEX & SEMAPHORE) ---
extern SemaphoreHandle_t i2cMutex;      // Bảo vệ Bus I2C_0 (Wire) cho LCD và ToF
extern SemaphoreHandle_t i2c1Mutex;     // Bảo vệ Bus I2C_1 (Wire1) cho IMU và PCF8574
extern SemaphoreHandle_t sensorMutex;   // Bảo vệ cấu trúc dữ liệu SensorData
extern SemaphoreHandle_t menuMutex;     // Bảo vệ trạng thái Menu
extern SemaphoreHandle_t uartTxMutex;   // Bảo vệ luồng gửi UART xuống Mega
extern SemaphoreHandle_t pcfSemaphore;  // Semaphore kích hoạt tác vụ đọc PCF8574
extern portMUX_TYPE encoderMux;

// --- ĐIỀU PHỐI ĐỘNG CƠ & VỊ TRÍ CHẠY VÒNG KÍN ---
extern float targetFL, targetFR, targetRL, targetRR;
extern float targetFL_cms, targetFR_cms, targetRL_cms, targetRR_cms;
extern long  targetEncFL, targetEncFR, targetEncRL, targetEncRR;
extern float errSumFL, errSumFR, errSumRL, errSumRR;

extern bool posCtrlActiveFL, posCtrlActiveFR, posCtrlActiveRL, posCtrlActiveRR;

// --- ĐIỀU PHỐI PHÍM TẮT & CHƯƠNG TRÌNH THI ĐẤU ---
#define TOTAL_ASSIGNABLE 11
extern const char* assignableNames[TOTAL_ASSIGNABLE];
extern int btnC1_target;
extern int btnC2_target;
extern int btnC3_target;
extern int activeCompProgram;
extern int primedTarget;
extern int currentPressedBtn;
extern volatile bool pendingSaveParams;

extern CompRuntime comp;

// --- TRẠNG THÁI HIỆU CHUẨN TỰ ĐỘNG PID ---
extern CalibState calibState;
extern unsigned long calibStartMs;
extern int calibWhiteAvg;
extern int calibBlackAvg;
extern CalibStep calibLineStep;

// --- TRẠNG THÁI PHÍM NHẤN CẢM BIẾN TIỆM CẬN PCF ---
extern volatile bool pcf_btnStart;
extern volatile bool pcf_btnStop;
extern volatile bool pcf_btnC1;
extern volatile bool pcf_btnC2;
extern volatile bool pcf_btnC3;

// --- BIẾN XOAY MENU ĐỒNG BỘ SỬ CHIA SẺ NGOÀI ---
extern volatile int  menuDelta;
extern volatile bool menuShortPressFlag;
extern volatile bool menuLongPressFlag;
extern bool btnShortPress;
extern bool btnLongPress;

// --- ĐA NHIỆM FREERTOS HANDLES ---
extern TaskHandle_t EncoderTaskHandle;
extern TaskHandle_t MenuTaskHandle;
extern TaskHandle_t LCDTaskHandle;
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
extern TaskHandle_t PCF8574_TaskHandle;

// --- CHỨC NĂNG HỆ THỐNG & CHUYỂN ĐỘNG TOÀN CỤC ---
void cmdMove(int vx, int vy, int w);
void cmdBrake();
void cmdStop();
void cmdRotW_Onboard(float rotFL, float rotFR, float rotRL, float rotRR);
void clearPreciseMove();
void resetIMUToZero();
void saveParams();
void loadParams();
void sendToMega(String cmd);
void parseMegaHighSpeedData(String raw);
void tcaSelect(uint8_t ch);

// --- LỚP PHẦN CỨNG (HAL INTERFACES) ---
bool imu_init();
void imu_read_task(void* pv);
bool tof_init();
void read_single_tof(int idx, uint8_t tcaCh);
bool io_expander_init();
void io_expander_task(void* pv);
void encoder_task(void* pv);
void uart_task(void* pv);

// --- LỚP ĐIỀU KHIỂN & GIAO DIỆN (CONTROL & UI) ---
void motor_control_task(void* pv);
void telemetry_send_task(void* pv);

// --- CÁC HÀM HIỂN THỊ LCD TIỆN ÝCH ---
void lcdLine(int row, String s);
String formatLcdLine(String itemText, bool isSelected, int maxWidth);
void displayListMenu(const char** items, int count, int selected, const char* title);
void updateLCD();

// --- CÁC API CHIẾN THUẬT THI ĐẤU TỰ ĐỘNG ---
void comp_prime_global(int button, int target);
void comp_start();
void comp_pause();
void comp_resume();
void comp_reset();
bool comp_isActive();
void comp_update();
void comp_updateLCD();

// --- THUẬT TOÁN TỰ HÀNH PHỤ TRỢ (COORDINATED ALGORITHMS) ---
void runLineFollowing();
void runObstacle();

// --- THUẬT TOÁN TỰ ĐỘNG HIỆU CHUẨN PID GIMBAL (AUTO PID TUNE) ---
void calib_begin();
bool calib_isActive();
void calib_update();
void calib_handleBtn(int delta, bool sel, bool bk);
void calib_updateLCD();