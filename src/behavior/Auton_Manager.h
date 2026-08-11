#pragma once
#include <Arduino.h>
#include "config/robot_types.h"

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

extern CompRuntime comp;

void comp_prime_global(int button, int target);
void comp_start();
void comp_pause();
void comp_resume();
void comp_reset();
bool comp_isActive();
void comp_update();
void comp_updateLCD();
bool auton_handleInput(int delta, bool sel, bool bk);

bool auton_processDispenseBall(int targetCount);
bool auton_processReceiveBall();
void auton_resetDispenseState();
void auton_resetReceiveState();

void executeAutonTask();