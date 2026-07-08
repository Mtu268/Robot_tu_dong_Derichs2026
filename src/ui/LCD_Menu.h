#pragma once
#include <Arduino.h>

// --- KHAI BÁO CÁC TÁC VỤ ĐA NHIỆM MENU LCD ---
void EncoderTask(void* pv);
void MenuTask(void* pv);
void LCDTask(void* pv);