#pragma once
#include <Arduino.h>

struct ParamDef { 
  const char* name; 
  int type; // 0: float, 1: int
};

enum MenuState {
  MENU_MAIN,          
  MENU_AUTO,          
  MENU_AUTO_RUNNING,  
  MENU_MONITOR,       
  MENU_PARAMS,        
  MENU_PARAMS_EDIT,   
  MENU_STATUS,        
  MENU_COMP,          
  MENU_COMP_ASSIGN,
  MENU_TEST_IO,
  MENU_CHUAN_STEPS,
  MENU_CHUAN_EDIT_STEP,
  MENU_TEST2_STEPS,    
  MENU_TEST2_EDIT_STEP,
  MENU_TEST3_STEPS,
  MENU_TEST3_EDIT_STEP
};

enum RobotMode {
  MODE_IDLE,
  MODE_AUTO
};

enum CompState {
  COMP_IDLE,          
  COMP_PRIMED,        
  COMP_RUNNING,       
  COMP_PAUSED,        
  COMP_STOPPING       
};

struct CompRuntime {
  CompState state = COMP_IDLE;
  unsigned long stateStartMs = 0;
};

struct TestStepConfig {
  int   speed;    
  float timeSec;  
};

struct SensorData {
  float    roll = 0.0f;       
  float    pitch = 0.0f;      
  float    yaw = 0.0f;        
  float    accelX = 0.0f;     
  float    accelY = 0.0f;     
  float    accelZ = 0.0f;     
  uint16_t dist[4] = {9999, 9999, 9999, 9999}; // Front, Back, Left, Right
  uint16_t line[4] = {0};                      // line[0] = 5-bit CTRT5000L
  int32_t  enc[4] = {0};      
  float    speed[4] = {0.0f}; 
};

struct RobotParams {
  float    kp = 1.00f;               
  float    ki = 0.08f;               
  float    kd = 0.00f;               
  float    lineKp = 0.80f;           
  float    lineKd = 0.20f;           
  int      baseSpeed = 15;           
  int      maxSpeed = 25;            
  uint16_t obstacleThresh = 200;     
  uint16_t stopPoleDist = 80;        
  uint16_t stopReceiveDist = 150;    
  uint16_t bucKeepDist = 150;        
  uint16_t receiveTimeSec = 10;      
  int      ruloSpeed = 30;           
  uint16_t straightTimeSec = 5;      
  uint16_t targetBallCount = 3;      
  uint16_t tofOffset = 60;          
  float    yawOffset = 0.0f;        
  float    rollOffset = 0.0f;       
  float    pitchOffset = 0.0f;      
};

struct NewSensorIO {
  bool proximity[4] = {false, false, false, false}; 
  bool limit[3]     = {false, false, false};        
  uint8_t rawPCF1   = 0xFF; 
  uint8_t rawPCF2   = 0xFF; 

  bool ballInHopper  = false;  // PCF2 P6
  bool ballAtOutlet  = false;  // PCF2 P7
  uint16_t dispensedCount = 0; 
  bool hopperHasBall = true;   
};

struct HealthStatus {
  bool tcaOK     = false;
  bool mpuOK     = false;
  bool vl53OK[4] = {false, false, false, false};
  bool megaOK    = false;
  bool lineOK    = false;
  bool encOK     = false;
  bool pcf1OK    = false;
  bool pcf2OK    = false;

  unsigned long lastMegaRx = 0;
  unsigned long lastLineRx = 0;
  unsigned long lastEncRx  = 0;
};