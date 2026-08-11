#include <Preferences.h>
#include "config/global_sync.h"

Preferences prefs;

void saveParams() {
  prefs.begin("robot_params", false);

  prefs.putFloat("kp", params.kp);
  prefs.putFloat("ki", params.ki);
  prefs.putFloat("kd", params.kd);
  prefs.putFloat("lineKp", params.lineKp);
  prefs.putFloat("lineKd", params.lineKd);

  prefs.putInt("baseSpeed", params.baseSpeed);
  prefs.putInt("maxSpeed", params.maxSpeed);
  prefs.putUShort("obsThresh", params.obstacleThresh);
  prefs.putUShort("stopPole", params.stopPoleDist);
  prefs.putUShort("stopRecv", params.stopReceiveDist);
  prefs.putUShort("bucKeep", params.bucKeepDist);
  prefs.putUShort("recvTime", params.receiveTimeSec);
  prefs.putInt("ruloSpeed", params.ruloSpeed);
  prefs.putUShort("straightTime", params.straightTimeSec);
  prefs.putUShort("targetBall", params.targetBallCount);
  prefs.putUShort("tofOffset", params.tofOffset);

  prefs.putInt("btnC1", btnC1_target);
  prefs.putInt("btnC2", btnC2_target);
  prefs.putInt("btnC3", btnC3_target);
  prefs.putInt("btnC4", btnC4_target);

  // Save 18 steps for Chuong Trinh Chuan
  for (int i = 0; i < 18; i++) {
    char keySpd[16], keyTim[16];
    snprintf(keySpd, sizeof(keySpd), "ch_s_%d", i);
    snprintf(keyTim, sizeof(keyTim), "ch_t_%d", i);
    prefs.putInt(keySpd, chuanSteps[i].speed);
    prefs.putFloat(keyTim, chuanSteps[i].timeSec);
  }

  // Save 19 steps for Test 2
  for (int i = 0; i < 19; i++) {
    char keySpd[16], keyTim[16];
    snprintf(keySpd, sizeof(keySpd), "t2_s_%d", i);
    snprintf(keyTim, sizeof(keyTim), "t2_t_%d", i);
    prefs.putInt(keySpd, test2Steps[i].speed);
    prefs.putFloat(keyTim, test2Steps[i].timeSec);
  }

  // Save 10 steps for Test 3
  for (int i = 0; i < 10; i++) {
    char keySpd[16], keyTim[16];
    snprintf(keySpd, sizeof(keySpd), "t3_s_%d", i);
    snprintf(keyTim, sizeof(keyTim), "t3_t_%d", i);
    prefs.putInt(keySpd, test3Steps[i].speed);
    prefs.putFloat(keyTim, test3Steps[i].timeSec);
  }

  prefs.end();
  Serial.println("[NVS_STORAGE] All Parameters saved to Flash.");
}

void loadParams() {
  prefs.begin("robot_params", true);

  params.kp = prefs.getFloat("kp", 1.00f);
  params.ki = prefs.getFloat("ki", 0.08f);
  params.kd = prefs.getFloat("kd", 0.00f);
  params.lineKp = prefs.getFloat("lineKp", 0.80f);
  params.lineKd = prefs.getFloat("lineKd", 0.20f);

  params.baseSpeed      = prefs.getInt("baseSpeed", 20);
  params.maxSpeed       = prefs.getInt("maxSpeed", 40);
  params.obstacleThresh = prefs.getUShort("obsThresh", 200);
  params.stopPoleDist   = prefs.getUShort("stopPole", 80);
  params.stopReceiveDist= prefs.getUShort("stopRecv", 150);
  params.bucKeepDist    = prefs.getUShort("bucKeep", 150);
  params.receiveTimeSec = prefs.getUShort("recvTime", 10);
  params.ruloSpeed      = prefs.getInt("ruloSpeed", 30);
  params.straightTimeSec= prefs.getUShort("straightTime", 5);
  params.targetBallCount= prefs.getUShort("targetBall", 3);
  params.tofOffset      = prefs.getUShort("tofOffset", 0);

  btnC1_target = prefs.getInt("btnC1", 0);
  btnC2_target = prefs.getInt("btnC2", 8);
  btnC3_target = prefs.getInt("btnC3", 9);
  btnC4_target = prefs.getInt("btnC4", 10);

  // Load 18 steps for Chuong Trinh Chuan
  for (int i = 0; i < 18; i++) {
    char keySpd[16], keyTim[16];
    snprintf(keySpd, sizeof(keySpd), "ch_s_%d", i);
    snprintf(keyTim, sizeof(keyTim), "ch_t_%d", i);
    chuanSteps[i].speed   = prefs.getInt(keySpd, 25);
    chuanSteps[i].timeSec = prefs.getFloat(keyTim, 2.0f);
  }

  // Load 19 steps for Test 2
  for (int i = 0; i < 19; i++) {
    char keySpd[16], keyTim[16];
    snprintf(keySpd, sizeof(keySpd), "t2_s_%d", i);
    snprintf(keyTim, sizeof(keyTim), "t2_t_%d", i);
    test2Steps[i].speed   = prefs.getInt(keySpd, 25);
    test2Steps[i].timeSec = prefs.getFloat(keyTim, 2.0f);
  }

  // Load 10 steps for Test 3
  for (int i = 0; i < 10; i++) {
    char keySpd[16], keyTim[16];
    snprintf(keySpd, sizeof(keySpd), "t3_s_%d", i);
    snprintf(keyTim, sizeof(keyTim), "t3_t_%d", i);
    test3Steps[i].speed   = prefs.getInt(keySpd, 25);
    test3Steps[i].timeSec = prefs.getFloat(keyTim, 2.0f);
  }

  prefs.end();
  Serial.println("[NVS_STORAGE] All Parameters loaded from Flash.");
}