#include "config/global_sync.h"

void setRelay(int channel, bool state) {
  sendToMega("$RELAY," + String(channel) + "," + String(state ? 1 : 0));
  Serial.printf("[HAL_PERIPH] Relay %d -> %s\n", channel, state ? "ON" : "OFF");
}

void setServo(int channel, int angle) {
  angle = constrain(angle, 0, 180);
  sendToMega("$SERVO," + String(channel) + "," + String(angle));
  Serial.printf("[HAL_PERIPH] Servo %d -> %d deg\n", channel, angle);
}