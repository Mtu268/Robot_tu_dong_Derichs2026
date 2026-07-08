#include "Auton_Manager.h"
#include "NavMap.h"
#include "config/global_sync.h" // KHẮC PHỤC: Khai báo liên kết ngoài để nhận diện saveParams và cmdRotW_Onboard!

// CÁC HẰNG SỐ ĐỒNG BỘ ĐƠN VỊ VẬT LÝ TRÊN BÁNH XE 96MM
const float WHEEL_CIRCUMFERENCE_CM = 30.1592f; 
const float TICKS_PER_CM = 20.3718f;           // 614.4 xung / 30.1592 cm

// Hàm gửi lệnh vị trí bánh xe trực tiếp lên bộ điều khiển động cơ
void movePreciseRotations(float fl, float fr, float rl, float rr) {
  cmdRotW_Onboard(fl, fr, rl, rr);
}

// Hàm di chuyển tịnh tiến đa hướng Mecanum bằng đơn vị Centimet (cm)
void cmdMoveDistanceCM(float dx_cm, float dy_cm, float speed_cms) {
  float distFL = dy_cm + dx_cm;
  float distFR = dy_cm - dx_cm;
  float distRL = dy_cm - dx_cm;
  float distRR = dy_cm + dx_cm;

  float rotFL = distFL * TICKS_PER_CM;
  float rotFR = distFR * TICKS_PER_CM;
  float rotRL = distRL * TICKS_PER_CM;
  float rotRR = distRR * TICKS_PER_CM;

  movePreciseRotations(rotFL / 614.4f, rotFR / 614.4f, rotRL / 614.4f, rotRR / 614.4f);
}

// ============================================================
//  CHI TIẾT CÁC KỊCH BẢN CHẠY THI ĐẤU (STRATEGIES)
// ============================================================

void runProgram_RedAttackLeft() {
  int speed = constrain(params.baseSpeed, 0, params.maxSpeed);
  switch (subStep) {
    case 0:
      turnCtrl.begin(270.0f);
      subStep = 1;
      break;
    case 1:
      if (turnCtrl.isDone()) {
        nav_setYawRef(270.0f);
        subStep = 2;
      }
      break;
    case 2:
      nav_followLine(speed);
      if (sensor.dist[0] < params.obstacleThresh) { 
        cmdBrake();
        setRelay(0, true); 
        stateTimer = millis();
        subStep = 3;
      }
      break;
    case 3:
      if (millis() - stateTimer > 1000) { 
        turnCtrl.begin(90.0f); 
        subStep = 4;
      }
      break;
    case 4:
      if (turnCtrl.isDone()) {
        nav_setYawRef(90.0f);
        subStep = 5;
      }
      break;
    case 5:
      nav_followLine(speed);
      if (junction_detect()) { 
        cmdBrake();
        setRelay(0, false); 
        comp_reset();
      }
      break;
  }
}

void runProgram_BlueAttackRight() {
  int speed = constrain(params.baseSpeed, 0, params.maxSpeed);
  switch (subStep) {
    case 0:
      turnCtrl.begin(90.0f);
      subStep = 1;
      break;
    case 1:
      if (turnCtrl.isDone()) {
        nav_setYawRef(90.0f);
        subStep = 2;
      }
      break;
    case 2:
      nav_followLine(speed);
      if (sensor.dist[0] < params.obstacleThresh) { 
        cmdBrake();
        setRelay(8, true); 
        stateTimer = millis();
        subStep = 3;
      }
      break;
    case 3:
      if (millis() - stateTimer > 1500) {
        setRelay(8, false);
        comp_reset();
      }
      break;
  }
}

void runProgram_ObstacleSlope() {
  float tilt = sensor.pitch; 
  int speedCompensation = 0;
  
  if (tilt > 5.0f) { 
    speedCompensation = 40; 
  }
  
  int speed = constrain(params.baseSpeed + speedCompensation, 0, params.maxSpeed);
  int sideSpeed = constrain(params.baseSpeed, 0, params.maxSpeed); 

  switch (subStep) {
    case 0:
      nav_setYawRef(0.0f);
      subStep = 1;
      break;
    case 1:
      nav_followLine(speed);
      if (sensor.dist[0] < params.obstacleThresh) { 
        cmdBrake();
        stateTimer = millis();
        subStep = 2;
      }
      break;
    case 2:
      cmdMoveRamped(sideSpeed, 0, 0);
      if (millis() - stateTimer > 1200) {
        cmdBrake();
        subStep = 3;
      }
      break;
    case 3:
      nav_setYawRef(0.0f);
      subStep = 4;
      break;
    case 4:
      nav_followLine(speed);
      if (junction_detect()) {
        cmdBrake();
        comp_reset();
      }
      break;
  }
}

void runProgram_FullMatch() {
  switch (subStep) {
    case 0:
      subStep = 1;
      break;
    case 1:
      if (sensor.dist[0] < STOP_DIST_MM) {
        cmdBrake();
        setRelay(1, true); 
        stateTimer = millis();
        subStep = 2;
      }
      break;
    case 2:
      if (millis() - stateTimer > 800) {
        setRelay(1, false);
        comp_reset();
      }
      break;
  }
}

void runProgram_GripChallenge() {
  switch (subStep) {
    case 0:
      movePreciseRotations(5.5, 5.5, 5.5, 5.5);
      stateTimer = millis();
      subStep = 1;
      break;
    case 1:
      if (millis() - stateTimer > 3000) {
        setRelay(2, true); 
        stateTimer = millis();
        subStep = 2;
      }
      break;
    case 2:
      if (millis() - stateTimer > 1000) {
        movePreciseRotations(-3.0, -3.0, -3.0, -3.0);
        comp_reset();
      }
      break;
  }
}

static float circleTheta1 = 0;
void runProgram_CircleConstantHeading() {
  circleTheta1 += 0.03f; 
  int speed = constrain(params.baseSpeed, 0, params.maxSpeed);
  int vx = (int)(speed * cos(circleTheta1));
  int vy = (int)(speed * sin(circleTheta1));
  
  float yawErr = 0.0f - sensor.yaw;
  while(yawErr > 180) yawErr -= 360;
  while(yawErr < -180) yawErr += 360;
  int w = constrain((int)(yawErr * 1.5f), -60, 60);

  // Giao tiếp trực tiếp không qua Ramping để dọn sạch trễ pha
  cmdMove(vx, vy, w);
}

// ============================================================
//  CHƯƠNG TRÌNH 7: QUỸ ĐẠO TRÒN TỰ XOAY THÂN MƯỢT MÀ KHÔNG TRỄ PHA
// ============================================================
static float circleTheta2 = 0;
static float targetSpinYaw = 0;
void runProgram_CircleWithSpin() {
  circleTheta2 += 0.03f; 
  if (circleTheta2 >= 2.0f * PI) {
    circleTheta2 -= 2.0f * PI;
  }

  int speed = constrain(params.baseSpeed, 0, params.maxSpeed);
  float vx_world = (float)speed * cos(circleTheta2);
  float vy_world = (float)speed * sin(circleTheta2);

  targetSpinYaw += 6.5f; 
  if (targetSpinYaw >= 360.0f) {
    targetSpinYaw -= 360.0f;
  }

  float yawErr = targetSpinYaw - sensor.yaw;
  while (yawErr > 180.0f)  yawErr -= 360.0f;
  while (yawErr < -180.0f) yawErr += 360.0f;
  int w = constrain((int)(yawErr * 2.2f), -130, 130);

  float yaw_rad = sensor.yaw * DEG_TO_RAD;
  float cos_y = cos(yaw_rad);
  float sin_y = sin(yaw_rad);

  int vx_robot = (int)(vx_world * cos_y + vy_world * sin_y);
  int vy_robot = (int)(-vx_world * sin_y + vy_world * cos_y);

  // SỬA: Sử dụng cmdMove trực tiếp thay cho cmdMoveRamped giúp chuyển hướng tức thời!
  cmdMove(vx_robot, vy_robot, w);
}

// ============================================================
//  CHƯƠNG TRÌNH 8 [MỚI]: QUỸ ĐẠO CHỮ THẬP XOAY TRÒN LIÊN TỤC (FIELD-CENTRIC)
//  Giải quyết triệt để lỗi đi xiên và lỗi tự quay từ từ sau khi kết thúc!
// ============================================================
static float targetSpinYaw8 = 0.0f;
static bool initStep8 = false;

void runProgram_Traj30cm45deg() {
  // Tự động giải phóng trạng thái khi chương trình dừng khẩn cấp hoặc hoàn tất
  if (!comp_isActive()) {
    initStep8 = false;
    return;
  }

  // Khởi tạo mốc thời gian và hướng xoay ban đầu ở bước chạy đầu tiên
  if (subStep == 0 && !initStep8) {
    stateTimer = millis();
    targetSpinYaw8 = sensor.yaw;
    initStep8 = true;
    Serial.println("[SPIN_CROSS] Khởi động chương trình Chữ Thập Xoay Tròn!");
  }

  // 1. TÍNH TOÁN GA VÀ TỐC ĐỘ XOAY LIÊN TỤC
  int speed = constrain(params.baseSpeed, 0, params.maxSpeed);
  
  // Tốc độ tự xoay quanh trục (Spin Rate) bốc lửa
  targetSpinYaw8 += 6.5f; 
  if (targetSpinYaw8 >= 360.0f) {
    targetSpinYaw8 -= 360.0f;
  }

  // Điều khiển vòng kín PID bù góc bám sát mục tiêu thông qua cảm biến Gyroscope
  float yawErr = targetSpinYaw8 - sensor.yaw;
  while (yawErr > 180.0f)  yawErr -= 360.0f;
  while (yawErr < -180.0f) yawErr += 360.0f;
  int w = constrain((int)(yawErr * 2.2f), -130, 130);

  // 2. KHAI BÁO VÉCTƠ VẬN TỐC THEO HỆ TỌA ĐỘ PHÒNG TUYỆT ĐỐI (WORLD-FRAME)
  float vx_world = 0.0f;
  float vy_world = 0.0f;

  switch (subStep) {
    case 0: // CHẶNG 1: TIẾN THẲNG TUYỆT ĐỐI (Phòng Y+) trong 1.5 giây
      vx_world = 0.0f;
      vy_world = (float)speed;
      if (millis() - stateTimer > 1500) {
        stateTimer = millis();
        subStep = 1;
        Serial.println("[SPIN_CROSS] Chuyển hướng: Lùi thẳng về!");
      }
      break;

    case 1: // CHẶNG 2: LÙI THẲNG TUYỆT ĐỐI (Phòng Y-) trong 1.5 giây
      vx_world = 0.0f;
      vy_world = -(float)speed;
      if (millis() - stateTimer > 1500) {
        stateTimer = millis();
        subStep = 2;
        Serial.println("[SPIN_CROSS] Chuyển hướng: Lướt sang Trái!");
      }
      break;

    case 2: // CHẶNG 3: LƯỚT NGANG SANG TRÁI TUYỆT ĐỐI (Phòng X-) trong 1.5 giây
      vx_world = -(float)speed;
      vy_world = 0.0f;
      if (millis() - stateTimer > 1500) {
        stateTimer = millis();
        subStep = 3;
        Serial.println("[SPIN_CROSS] Chuyển hướng: Lướt sang Phải!");
      }
      break;

    case 3: // CHẶNG 4: LƯỚT NGANG SANG PHẢI TUYỆT ĐỐI (Phòng X+) trong 1.5 giây
      vx_world = (float)speed;
      vy_world = 0.0f;
      if (millis() - stateTimer > 1500) {
        cmdBrake(); // Phanh lập tức động cơ dừng bánh
        initStep8 = false; // Reset cờ để sẵn sàng cho lần chạy sau
        Serial.println("[SPIN_CROSS] Hoàn tất chu trình Chữ Thập Xoay Tròn!");
        comp_reset(); 
        return; // SỬA CHÍ MẠNG: Thoát khẩn cấp, ngăn chặn việc tính lượng giác đè lên lệnh phanh!
      }
      break;

    default:
      cmdBrake();
      initStep8 = false;
      comp_reset();
      return; // SỬA CHÍ MẠNG: Đảm bảo thoát luồng ngay lập tức khi xảy ra lỗi bước chạy
      break;
  }

  // 3. MA TRẬN XOAY LƯỢNG GIÁC CHUYỂN TRỤC (Field-Centric Transformation)
  float yaw_rad = sensor.yaw * DEG_TO_RAD;
  float cos_y = cos(yaw_rad);
  float sin_y = sin(yaw_rad);

  int vx_robot = (int)(vx_world * cos_y + vy_world * sin_y);
  int vy_robot = (int)(-vx_world * sin_y + vy_world * cos_y);

  // SỬA CHÍ MẠNG: Sử dụng cmdMove trực tiếp thay cho cmdMoveRamped
  // Việc loại bỏ Ramping đối với vector lượng giác xoay tròn tần số cao giúp dọn sạch 100% trễ pha,
  // bắt robot phải đi thẳng băng theo đúng hệ trục phòng tuyệt đối!
  cmdMove(vx_robot, vy_robot, w);
}

void runProgram_TestMotor() {
  switch (subStep) {
    case 0:
      movePreciseRotations(3.0f, 0.0f, 0.0f, 0.0f);
      subStep = 1;
      stateTimer = millis();
      break;
    case 1:
      if (!preciseMoveActive && (millis() - stateTimer > 300)) {
        movePreciseRotations(0.0f, 3.0f, 0.0f, 0.0f);
        subStep = 2;
        stateTimer = millis();
      }
      break;
    case 2:
      if (!preciseMoveActive && (millis() - stateTimer > 300)) {
        movePreciseRotations(0.0f, 0.0f, 3.0f, 0.0f);
        subStep = 3;
        stateTimer = millis();
      }
      break;
    case 3:
      if (!preciseMoveActive && (millis() - stateTimer > 300)) {
        movePreciseRotations(0.0f, 0.0f, 0.0f, 3.0f);
        subStep = 4;
        stateTimer = millis();
      }
      break;
    case 4:
      if (!preciseMoveActive && (millis() - stateTimer > 300)) {
        comp_reset();
      }
      break;
  }
}

// --- BỘ ĐIỀU PHỐI CUỘC THI THI ĐẤU ---
void executeAutonTask() {
  switch (primedTarget) {
    case 0: runProgram_RedAttackLeft();   break;
    case 1: runProgram_BlueAttackRight();  break;
    case 2: runProgram_ObstacleSlope();    break;
    case 3: runProgram_FullMatch();        break;
    case 4: runProgram_GripChallenge();    break;
    case 5: runProgram_CircleConstantHeading(); break;
    case 6: runProgram_CircleWithSpin();   break;
    case 7: runProgram_Traj30cm45deg();    break; 
    case 8: runProgram_TestMotor();        break; 
    
    case 9: 
      params.yawOffset   += sensor.yaw; 
      params.rollOffset  += sensor.roll;
      params.pitchOffset += sensor.pitch;
      saveParams(); 
      comp_reset(); 
      break;

    case 10: 
      movePreciseRotations(-5.0, -5.0, -5.0, -5.0);
      comp_reset();
      break;
  }
}