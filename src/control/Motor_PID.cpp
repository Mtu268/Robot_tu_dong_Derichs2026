#include "Motor_PID.h"
#include "../config/global_sync.h"

void motor_pid_init() {
  clearPreciseMove();
}

void motor_control_task(void* pv) {
  TickType_t xLastWakeTime = xTaskGetTickCount();
  const TickType_t xFrequency = pdMS_TO_TICKS(20); // Chu kỳ tính toán chính xác 20ms (50Hz)

  static int actualPWM[4] = {0, 0, 0, 0};
  static float filtered_speed[4] = {0.0f, 0.0f, 0.0f, 0.0f};
  const float alpha_filter = 0.35f; // Bộ lọc thông thấp dẹp răng cưa tốc độ thô

  while(true) {
    vTaskDelayUntil(&xLastWakeTime, xFrequency);

    long curFL = 0; long curFR = 0; long curRL = 0; long curRR = 0;
    if (xSemaphoreTake(sensorMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
      curFL = sensor.enc[0]; curFR = sensor.enc[1];
      curRL = sensor.enc[2]; curRR = sensor.enc[3];
      xSemaphoreGive(sensorMutex);
    }

    // Lọc mượt tốc độ bằng LPF dọn sạch răng cưa trước khi đổ vào bộ PI
    for (int i = 0; i < 4; i++) {
      filtered_speed[i] = alpha_filter * sensor.speed[i] + (1.0f - alpha_filter) * filtered_speed[i];
    }

    // Điều khiển vị trí Cascade độc lập ($ROTW)
    if (preciseMoveActive) {
      long errFL = targetEncFL - curFL; long errFR = targetEncFR - curFR;
      long errRL = targetEncRL - curRL; long errRR = targetEncRR - curRR;

      if (posCtrlActiveFL) {
        targetFL = constrain((float)errFL * K_pos, -120.0f, 120.0f);
        if (abs(errFL) < 12) { targetFL = 0; posCtrlActiveFL = false; }
      } else targetFL = 0;

      if (posCtrlActiveFR) {
        targetFR = constrain((float)errFR * K_pos, -120.0f, 120.0f);
        if (abs(errFR) < 12) { targetFR = 0; posCtrlActiveFR = false; }
      } else targetFR = 0;

      if (posCtrlActiveRL) {
        targetRL = constrain((float)errRL * K_pos, -120.0f, 120.0f);
        if (abs(errRL) < 12) { targetRL = 0; posCtrlActiveRL = false; }
      } else targetRL = 0;

      if (posCtrlActiveRR) {
        targetRR = constrain((float)errRR * K_pos, -120.0f, 120.0f);
        if (abs(errRR) < 12) { targetRR = 0; posCtrlActiveRR = false; }
      } else targetRR = 0;

      if (!posCtrlActiveFL && !posCtrlActiveFR && !posCtrlActiveRL && !posCtrlActiveRR) {
        preciseMoveActive = false;
        targetFL = 0; targetFR = 0; targetRL = 0; targetRR = 0;
        errSumFL = 0; errSumFR = 0; errSumRL = 0; errSumRR = 0;
      }
    }

    int targetPWM_FL = 0; int targetPWM_FR = 0; int targetPWM_RL = 0; int targetPWM_RR = 0;

    // --- TÍNH TOÁN BỘ PI TỐC ĐỘ CHO TỪNG BÁNH XE ---
    if (targetFL == 0) { targetPWM_FL = 0; errSumFL = 0; } 
    else {
      float error = targetFL - filtered_speed[0];
      errSumFL = constrain(errSumFL + error, -200, 200);
      int pi = (int)(params.kp * error + params.ki * errSumFL);
      targetPWM_FL = (targetFL > 0.1f) ? pi + MOTOR_DEADBAND_FF : pi - MOTOR_DEADBAND_FF;
    }

    if (targetFR == 0) { targetPWM_FR = 0; errSumFR = 0; } 
    else {
      float error = targetFR - filtered_speed[1];
      errSumFR = constrain(errSumFR + error, -200, 200);
      int pi = (int)(params.kp * error + params.ki * errSumFR);
      targetPWM_FR = (targetFR > 0.1f) ? pi + MOTOR_DEADBAND_FF : pi - MOTOR_DEADBAND_FF;
    }

    if (targetRL == 0) { targetPWM_RL = 0; errSumRL = 0; } 
    else {
      float error = targetRL - filtered_speed[2];
      errSumRL = constrain(errSumRL + error, -200, 200);
      int pi = (int)(params.kp * error + params.ki * errSumRL);
      targetPWM_RL = (targetRL > 0.1f) ? pi + MOTOR_DEADBAND_FF : pi - MOTOR_DEADBAND_FF;
    }

    if (targetRR == 0) { targetPWM_RR = 0; errSumRR = 0; } 
    else {
      float error = targetRR - filtered_speed[3];
      errSumRR = constrain(errSumRR + error, -200, 200);
      int pi = (int)(params.kp * error + params.ki * errSumRR);
      targetPWM_RR = (targetRR > 0.1f) ? pi + MOTOR_DEADBAND_FF : pi - MOTOR_DEADBAND_FF;
    }

    targetPWM_FL = constrain(targetPWM_FL, -255, 255);
    targetPWM_FR = constrain(targetPWM_FR, -255, 255);
    targetPWM_RL = constrain(targetPWM_RL, -255, 255);
    targetPWM_RR = constrain(targetPWM_RR, -255, 255);

    // BỘ GIA TỐC HẠN CHẾ SLEW-RATE (TĂNG TỐC MỊN CHỐNG SỤT NGUỒN)
    int maxRate = 10; 
    if (targetPWM_FL > actualPWM[0]) actualPWM[0] = min(targetPWM_FL, actualPWM[0] + maxRate);
    else if (targetPWM_FL < actualPWM[0]) actualPWM[0] = max(targetPWM_FL, actualPWM[0] - maxRate);
    
    if (targetPWM_FR > actualPWM[1]) actualPWM[1] = min(targetPWM_FR, actualPWM[1] + maxRate);
    else if (targetPWM_FR < actualPWM[1]) actualPWM[1] = max(targetPWM_FR, actualPWM[1] - maxRate);

    if (targetPWM_RL > actualPWM[2]) actualPWM[2] = min(targetPWM_RL, actualPWM[2] + maxRate);
    else if (targetPWM_RL < actualPWM[2]) actualPWM[2] = max(targetPWM_RL, actualPWM[2] - maxRate);

    if (targetPWM_RR > actualPWM[3]) actualPWM[3] = min(targetPWM_RR, actualPWM[3] + maxRate);
    else if (targetPWM_RR < actualPWM[3]) actualPWM[3] = max(targetPWM_RR, actualPWM[3] - maxRate);

    // Gửi trực tiếp chuỗi ga xuống driver Mega Slave
    if (xSemaphoreTake(uartTxMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
      MegaSerial.printf("$PWM,%d,%d,%d,%d\n", actualPWM[0], actualPWM[1], actualPWM[2], actualPWM[3]);
      xSemaphoreGive(uartTxMutex);
    }
  }
}