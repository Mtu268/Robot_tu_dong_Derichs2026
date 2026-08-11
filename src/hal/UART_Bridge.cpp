#include "hal/UART_Bridge.h"
#include "config/global_sync.h"

void sendToMega(String cmd) {
  if (xSemaphoreTake(uartTxMutex, pdMS_TO_TICKS(20)) == pdTRUE) {
    MegaSerial.println(cmd);
    xSemaphoreGive(uartTxMutex);
  }
}

void parseMegaHighSpeedData(String raw) {
  raw.trim();
  if (!raw.startsWith("$TELE,")) return;

  long e1 = 0, e2 = 0, e3 = 0, e4 = 0;
  int lineVal = 0;
  int dummy1 = 0, dummy2 = 0, dummy3 = 0;

  if (sscanf(raw.c_str(), "$TELE,%ld,%ld,%ld,%ld,%d,%d,%d,%d", 
             &e1, &e2, &e3, &e4, &lineVal, &dummy1, &dummy2, &dummy3) >= 5) {
    if (xSemaphoreTake(sensorMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
      sensor.enc[0] = e1;
      sensor.enc[1] = e2;
      sensor.enc[2] = e3;
      sensor.enc[3] = e4;
      sensor.line[0] = (uint16_t)lineVal;
      xSemaphoreGive(sensorMutex);
    }
    health.megaOK = true;
    health.lineOK = true;
    health.encOK  = true;
    health.lastMegaRx = millis();
  }
}

void uart_task(void* pv) {
  vTaskDelay(pdMS_TO_TICKS(300));
  String rxBuf = "";

  while (true) {
    while (MegaSerial.available() > 0) {
      char c = MegaSerial.read();
      if (c == '\n') {
        rxBuf.trim();
        if (rxBuf.length() > 0) {
          parseMegaHighSpeedData(rxBuf);
        }
        rxBuf = "";
      } else if (c != '\r') {
        rxBuf += c;
        if (rxBuf.length() > 128) rxBuf = "";
      }
    }
    vTaskDelay(pdMS_TO_TICKS(10));
  }
}