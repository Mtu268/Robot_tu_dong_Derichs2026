#pragma once
#include <Arduino.h>
#include "config/robot_types.h"

extern HardwareSerial MegaSerial;
extern SensorData     sensor;
extern RobotParams    params;
extern float          cf_yaw;
extern volatile bool  preciseMoveActive;

#define BALL_RECEIVE_PIN 35
#define POLE_CHECK_PIN   36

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

extern int subStep;
extern unsigned long stateTimer;
extern float ramped_vx;
extern float ramped_vy;
extern float ramped_w;
extern bool relayTestState;

extern int selectedKho;
extern bool selectedPoles[6];
extern int  targetPoleCursor;

void comp_prime_global(int button, int target);
void comp_start();
void comp_pause();
void comp_resume();
void comp_reset();
bool comp_isActive();
void comp_update();
void comp_updateLCD();
bool auton_handleInput(int delta, bool sel, bool bk);

void setRelay(int channel, bool state);
void setServo(int channel, int angle);
void setRuloSpeed(int speed);
void movePreciseRotations(float fl, float fr, float rl, float rr);
void cmdMoveDistanceCM(float dx_cm, float dy_cm, float speed_cms);
void cmdMoveRamped(int target_vx, int target_vy, int target_w);

void executeAutonTask();