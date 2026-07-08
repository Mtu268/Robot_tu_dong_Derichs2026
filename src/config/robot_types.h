#pragma once
#include <Arduino.h>

// Máy trạng thái hiển thị của hệ thống Menu LCD
enum MenuState {
  MENU_MAIN,          // Màn hình chọn Menu chính
  MENU_AUTO_CALIB,    // Màn hình chạy thuật toán Auto PID Calib
  MENU_AUTO,          // Màn hình chọn 3 chương trình cơ bản
  MENU_AUTO_RUNNING,  // Màn hình giám sát khi chạy chương trình cơ bản
  MENU_MONITOR,       // Màn hình giám sát sâu cảm biến (5 trang)
  MENU_PARAMS,        // Màn hình duyệt danh sách tham số (Params)
  MENU_PARAMS_EDIT,   // Màn hình chỉnh sửa giá trị cụ thể của tham số
  MENU_CALIB,         // Màn hình chọn các mục hiệu chuẩn
  MENU_CALIB_RUN,     // Màn hình thực thi hiệu chuẩn (vạch trắng/vạch đen/MPU)
  MENU_STATUS,        // Màn hình giám sát kết nối phần cứng (3 trang)
  MENU_COMP           // Màn hình chiến thuật thi đấu tự động (C1 - C3)
};

// Kiểu chế độ hoạt động chính của Robot
enum RobotMode {
  MODE_IDLE,
  MODE_AUTO
};

// Tiến trình Calib cảm biến dò Line quang học
enum CalibStep {
  CALIB_STEP_NONE,
  CALIB_STEP_WAIT_WHITE,
  CALIB_STEP_SHOW_WHITE,
  CALIB_STEP_PROMPT_BLACK,
  CALIB_STEP_WAIT_BLACK,
  CALIB_STEP_SHOW_BLACK,
  CALIB_STEP_DONE
};

// Máy trạng thái của chương trình Auto PID Calibration tự trị kiểu Gimbal
enum CalibState {
  CALIB_IDLE,
  CALIB_SPIN_LEFT,
  CALIB_SPIN_RIGHT,
  CALIB_SPIN_SHAKE,
  CALIB_COMPUTE,
  CALIB_ENDED
};

// Máy trạng thái chương trình thi đấu tự động
enum CompState {
  COMP_IDLE,          // Chờ kích hoạt phím nóng
  COMP_PRIMED,        // Đã khóa mục tiêu, chờ nhấn START để chạy tức thì
  COMP_RUNNING,       // Đang thực thi chiến thuật tự hành
  COMP_PAUSED,        // Đang tạm dừng khẩn cấp
  COMP_STOPPING       // Đang hãm phanh chủ động dừng xe an toàn
};

struct CompRuntime {
  CompState state = COMP_IDLE;
  unsigned long stateStartMs = 0;
};

// Cấu trúc định nghĩa phần tử Menu tham số
struct ParamDef {
  const char* name;
  int type; // 0: float, 1: int
};

// Cấu trúc đóng gói toàn bộ dữ liệu phản hồi từ các cảm biến thời gian thực
struct SensorData {
  float    roll = 0.0f;       // Góc nghiêng Roll tương đối (đã bù offset)
  float    pitch = 0.0f;      // Góc nghiêng Pitch tương đối (đã bù offset)
  float    yaw = 0.0f;        // Góc hướng Yaw tương đối (đã bù offset)
  float    accelX = 0.0f;     // Gia tốc trục X thô
  float    accelY = 0.0f;     // Gia tốc trục Y thô
  float    accelZ = 0.0f;     // Gia tốc trục Z thô
  uint16_t dist[4] = {9999, 9999, 9999, 9999}; // Khoảng cách 4 Laser VL53L0X (Front, Back, Left, Right)
  uint16_t line[4] = {0};     // Trạng thái nhị phân 8-bit của 4 mặt cảm biến dò line từ Mega
  int32_t  enc[4] = {0};      // Số xung Encoder tích lũy của 4 bánh xe gửi từ Mega
  float    speed[4] = {0.0f}; // Vận tốc RPM thực tế của 4 bánh xe gửi từ Mega
};

// Cấu trúc đóng gói tham số vận hành lưu trữ vĩnh viễn trên bộ nhớ Flash NVS
struct RobotParams {
  float    kp = 1.2f;               // Hệ số P của PID kiểm soát tốc độ bánh xe cơ sở
  float    ki = 0.05f;              // Hệ số I của PID kiểm soát tốc độ bánh xe cơ sở
  float    kd = 0.3f;               // Hệ số D của PID kiểm soát tốc độ bánh xe cơ sở
  float    lineKp = 0.8f;           // Hệ số P của thuật toán dò line (Line-Following)
  float    lineKd = 0.2f;           // Hệ số D của thuật toán dò line (Line-Following)
  int      baseSpeed = 150;         // Tốc độ di chuyển cơ sở (constrain theo dải an toàn)
  int      maxSpeed = 220;          // Giới hạn tốc độ tối đa không cho phép vượt qua
  uint16_t obstacleThresh = 200;    // Khoảng cách phát hiện vật cản (mm) của VL53L0X
  uint16_t lineThresh = 512;        // Ngưỡng so sánh tối ưu giữa vạch màu và nền sân
  float    yawOffset = 0.0f;        // Góc lệch tĩnh của trục Yaw dùng để reset tương đối về 0
  float    rollOffset = 0.0f;       // Góc lệch tĩnh của trục Roll dùng để reset tương đối về 0
  float    pitchOffset = 0.0f;      // Góc lệch tĩnh của trục Pitch dùng để reset tương đối về 0
  int      blackCalib = 0;          // Giá trị đo trung bình của vạch Đen thô để tính toán dải động
};

// Cấu trúc lưu trữ trạng thái sức khỏe phần cứng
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

// Cấu trúc bổ trợ lưu trạng thái các IO mới từ PCF8574
struct NewSensorIO {
  bool proximity[4] = {false, false, false, false}; // Trạng thái 4 cảm biến tiệm cận
  bool limit[3]     = {false, false, false};        // Trạng thái 3 công tắc hành trình
};

