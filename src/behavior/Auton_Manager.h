#pragma once
#include <Arduino.h>
#include "config/robot_types.h"

// --- LIÊN KẾT NGOÀI CÁC ĐỐI TƯỢNG HỆ THỐNG ---
extern HardwareSerial MegaSerial;
extern SensorData     sensor;
extern RobotParams    params;
extern float          cf_yaw;
extern volatile bool  preciseMoveActive;

// --- ĐỊNH NGHĨA PHÍM CẢM BIẾN ---
#define BALL_RECEIVE_PIN 35
#define POLE_CHECK_PIN   36

// --- DANH SÁCH CHƯƠNG TRÌNH THI ĐẤU ---
#define TOTAL_ASSIGNABLE 11
extern const char* assignableNames[TOTAL_ASSIGNABLE];
extern int btnC1_target;
extern int btnC2_target;
extern int btnC3_target;
extern int activeCompProgram;
extern int primedTarget;
extern int currentPressedBtn;

// --- BIẾN ĐIỀU PHỐI TIẾN TRÌNH CHẠY (DÙNG CHUNG CHO KỊCH BẢN) ---
extern int subStep;
extern unsigned long stateTimer;
extern float ramped_vx;
extern float ramped_vy;
extern float ramped_w;

// --- API CHIẾN THUẬT THI ĐẤU TỰ ĐỘNG ---
void comp_prime_global(int button, int target);
void comp_start();
void comp_pause();
void comp_resume();
void comp_reset();
bool comp_isActive();
void comp_update();
void comp_updateLCD();

// --- CÁC HÀM DI CHUYỂN BỔ TRỢ ---
void setRelay(int channel, bool state);
void movePreciseRotations(float fl, float fr, float rl, float rr);
void cmdMoveDistanceCM(float dx_cm, float dy_cm, float speed_cms);
void cmdMoveRamped(int target_vx, int target_vy, int target_w);

// --- NGUYÊN MẪU HÀM THỰC THI CHIẾN THUẬT (SẼ NẰM TRONG AUTON_STRATEGIES) ---
void executeAutonTask();

