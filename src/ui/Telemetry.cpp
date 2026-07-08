#include "ui/Telemetry.h"
#include "config/global_sync.h"
#include <ArduinoJson.h>

void telemetry_send_task(void* pv) {
  static StaticJsonDocument<1024> doc; 
  while(true) {
    doc.clear();
    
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
    
    String output;
    serializeJson(doc, output);
    Serial.println(output);
    
    vTaskDelay(pdMS_TO_TICKS(50)); 
  }
}