#pragma once
#include <Arduino.h>

struct ParamDef { 
  const char* name; 
  int type; // 0: float, 1: int
};

enum MenuState {
  MENU_MAIN,          
  MENU_AUTO_CALIB,    
  MENU_AUTO,          
  MENU_AUTO_RUNNING,  
  MENU_MONITOR,       
  MENU_PARAMS,        
  MENU_PARAMS_EDIT,   
  MENU_CALIB,         
  MENU_CALIB_RUN,     
  MENU_STATUS,        
  MENU_COMP,          
  MENU_COMP_ASSIGN,
  MENU_TEST_IO,
  MENU_TEST2_STEPS,    // Danh sách 19 step test 2
  MENU_TEST2_EDIT_STEP // Hiệu chỉnh tốc độ & thời gian cho step đã chọn
};

// Cấu trúc thông số cho từng bước trong chương trình Test 2
struct TestStepConfig {
  int   speed;    // Tốc độ di chuyển (0 - 255)
  float timeSec;  // Thời gian thực thi (giây)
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

enum CalibState {
  CALIB_IDLE,
  CALIB_SPIN_LEFT,
  CALIB_SPIN_RIGHT,
  CALIB_SPIN_SHAKE,
  CALIB_COMPUTE,
  CALIB_ENDED
};

enum CalibStep {
  CALIB_STEP_NONE,
  CALIB_STEP_WAIT_WHITE,
  CALIB_STEP_SHOW_WHITE,
  CALIB_STEP_PROMPT_BLACK,
  CALIB_STEP_WAIT_BLACK,
  CALIB_STEP_SHOW_BLACK,
  CALIB_STEP_DONE
};

struct SensorData {
  float    roll = 0.0f;       
  float    pitch = 0.0f;      
  float    yaw = 0.0f;        
  float    accelX = 0.0f;     
  float    accelY = 0.0f;     
  float    accelZ = 0.0f;     
  uint16_t dist[4] = {9999, 9999, 9999, 9999}; 
  uint16_t line[4] = {0};     
  int32_t  enc[4] = {0};      
  float    speed[4] = {0.0f}; 
};

struct RobotParams {
  float    kp = 1.00f;               // 0: KP Motor
  float    ki = 0.08f;               // 1: KI Motor
  float    kd = 0.00f;               // 2: KD Motor
  float    lineKp = 0.80f;           // 3: KP Line
  float    lineKd = 0.20f;           // 4: KD Line
  int      baseSpeed = 15;           // 5: Base Speed
  int      maxSpeed = 25;            // 6: Max Speed
  uint16_t obstacleThresh = 200;     // 7: Obs Thresh mm
  int      whiteCalib = 100;         // 8: White Calib
  int      blackCalib = 900;         // 9: Black Calib
  uint16_t stopPoleDist = 80;        // 10: Stop Pole mm
  uint16_t stopReceiveDist = 150;    // 11: Stop Recv mm
  uint16_t bucKeepDist = 150;        // 12: Keep Buc mm
  uint16_t receiveTimeSec = 10;      // 13: Recv Time sec
  int      ruloSpeed = 30;           // 14: Rulo Speed
  uint16_t straightTimeSec = 5;      // 15: Straight Time s (Chạy thẳng Test 2)
  uint16_t lineThresh = 500;         // Calculated line threshold (White + Black) / 2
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