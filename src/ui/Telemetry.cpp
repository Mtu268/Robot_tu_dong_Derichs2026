#include "ui/Telemetry.h"
#include "config/global_sync.h"
#include <ArduinoJson.h>

void telemetry_send_task(void* pv) {
  vTaskDelay(pdMS_TO_TICKS(1500)); 

  static StaticJsonDocument<1024> doc; 
  static int32_t lastEnc[4] = {0};
  static String usbRxBuffer = "";
  
  if (xSemaphoreTake(sensorMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
    for (int i = 0; i < 4; i++) {
      lastEnc[i] = sensor.enc[i];
    }
    xSemaphoreGive(sensorMutex);
  }

  while(true) {
    while (Serial.available() > 0) {
      char c = Serial.read();
      if (c == '\n') {
        usbRxBuffer.trim();
        if (usbRxBuffer.length() > 0) {
          parseUsbSerialCommand(usbRxBuffer);
        }
        usbRxBuffer = "";
      } else if (c != '\r') {
        usbRxBuffer += c;
        if (usbRxBuffer.length() > 128) usbRxBuffer = "";
      }
    }

    int32_t diffEnc[4] = {0};
    if (xSemaphoreTake(sensorMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
      for (int i = 0; i < 4; i++) {
        diffEnc[i] = sensor.enc[i] - lastEnc[i];
        lastEnc[i] = sensor.enc[i];
      }
      xSemaphoreGive(sensorMutex);
    }
    
    const float mm_per_tick = 0.49087f;
    float ds_FL = diffEnc[0] * mm_per_tick;
    float ds_FR = diffEnc[1] * mm_per_tick;
    float ds_RL = diffEnc[2] * mm_per_tick;
    float ds_RR = diffEnc[3] * mm_per_tick;
    
    float dx_robot = (ds_FL - ds_FR - ds_RL + ds_RR) / 4.0f;
    float dy_robot = (ds_FL + ds_FR + ds_RL + ds_RR) / 4.0f;
    
    float yaw_rad = sensor.yaw * DEG_TO_RAD;
    float cos_y = cos(yaw_rad);
    float sin_y = sin(yaw_rad);
    
    float dx_world = dx_robot * cos_y - dy_robot * sin_y;
    float dy_world = dx_robot * sin_y + dy_robot * cos_y;
    
    // ĐIỀU CHỈNH CHUẨN HỆ TỌA ĐỘ SÂN:
    // Tiến lên trên sơ đồ -> Tọa độ Y giảm dần
    phys_x += dx_world;
    phys_y -= dy_world; 

    doc.clear();
    doc["x"]     = phys_x;
    doc["y"]     = phys_y;
    doc["yaw"]   = sensor.yaw;
    doc["roll"]  = sensor.roll;
    doc["pitch"] = sensor.pitch;
    
    doc["front_distance"] = sensor.dist[0] / 10;
    doc["back_distance"]  = sensor.dist[1] / 10;
    doc["left_distance"]  = sensor.dist[2] / 10;
    doc["right_distance"] = sensor.dist[3] / 10;
    
    JsonArray front = doc.createNestedArray("front");
    JsonArray back  = doc.createNestedArray("back");
    JsonArray left  = doc.createNestedArray("left");
    JsonArray right = doc.createNestedArray("right");
    
    for(int i = 0; i < 8; i++) {
      front.add((sensor.line[0] >> (7 - i)) & 1);
      back.add((sensor.line[1] >> (7 - i)) & 1);
      left.add((sensor.line[2] >> (7 - i)) & 1);
      right.add((sensor.line[3] >> (7 - i)) & 1);
    }
    
    JsonArray speed = doc.createNestedArray("speed");
    JsonArray enc   = doc.createNestedArray("enc");
    for (int i = 0; i < 4; i++) {
      speed.add(sensor.speed[i]);
      enc.add(sensor.enc[i]);
    }
    
    JsonObject h = doc.createNestedObject("health");
    h["tca"]  = health.tcaOK;
    h["mpu"]  = health.mpuOK;
    h["mega"] = health.megaOK;
    h["line"] = health.lineOK;
    
    h["vl53_f"] = health.vl53OK[0];
    h["vl53_b"] = health.vl53OK[1];
    h["vl53_l"] = health.vl53OK[2];
    h["vl53_r"] = health.vl53OK[3];
    
    JsonArray prox = doc.createNestedArray("prox");
    JsonArray lim  = doc.createNestedArray("limit");
    for (int i = 0; i < 4; i++) prox.add(io_ext.proximity[i]);
    for (int i = 0; i < 3; i++) lim.add(io_ext.limit[i]);

    JsonArray p_arr = doc.createNestedArray("params");
    for (int i = 0; i < 16; i++) {
      p_arr.add(getParamByIndex(i));
    }
    
    String output;
    serializeJson(doc, output);
    Serial.println(output); 
    
    vTaskDelay(pdMS_TO_TICKS(50)); 
  }
}