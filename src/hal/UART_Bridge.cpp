#include "UART_Bridge.h"
#include "config/global_sync.h"

void uart_task(void* pv) {
  static String taskBuffer = "";
  while(true) {
    while (MegaSerial.available() > 0) {
      char c = MegaSerial.read();
      if (c == '\n') {
        taskBuffer.trim();
        if (taskBuffer.length() > 0) {
          parseMegaHighSpeedData(taskBuffer);
        }
        taskBuffer = "";
      } else if (c != '\r') {
        taskBuffer += c;
      }
    }
    vTaskDelay(pdMS_TO_TICKS(2)); 
  }
}