#include "hal/Peripheral_Bridge.h"
#include "hal/UART_Bridge.h"
#include "config/global_sync.h"

void setRelay(int channel, bool state) {
  sendToMega("$RELAY," + String(channel) + "," + String(state ? 1 : 0));
}

void setServo(int channel, int angle) {
  sendToMega("$SERVO," + String(channel) + "," + String(angle));
}

void setRuloSpeed(int speed) {
  speed = constrain(speed, -255, 255);
  sendToMega("$RULO," + String(speed));
}