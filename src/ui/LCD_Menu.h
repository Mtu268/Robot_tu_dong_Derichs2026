#pragma once
#include <Arduino.h>

void handleMenuInput(int delta);
void updateLCD();
void MenuTask(void* pv);
void LCDTask(void* pv);

void lcdLine(int row, String s);
String formatLcdLine(String itemText, bool isSelected, int maxWidth);