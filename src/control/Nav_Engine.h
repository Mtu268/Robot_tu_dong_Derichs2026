#pragma once
#include <Arduino.h>
#include "config/robot_types.h"
#include "config/global_sync.h"

// ============================================================
//  CONFIG BẢN ĐỒ & TOÀN CỤC HÀNH TRÌNH
// ============================================================
#define MAX_NODES          32
#define MAX_EDGES_PER_NODE  6
#define MAX_PATH_LEN       32

// Ngưỡng cảm biến và dải an toàn
#define JUNCTION_LINE_THRESH   0xF0   // Giao điểm khi phát hiện 4 mắt dò line cùng chạm vạch đen
#define JUNCTION_DEBOUNCE_MS   400    // Lọc nhiễu sườn cơ học giao điểm trong 400ms
#define SLOWDOWN_DIST_MM       250    // Cách đích 250mm bắt đầu phanh giảm tốc
#define STOP_DIST_MM           60     // Dừng hẳn khi khoảng cách laser < 60mm
#define TURN_TOLERANCE_DEG     3.0f   // Dung sai góc quay cho phép (độ)
#define TURN_TIMEOUT_MS        4000   // Hãm phanh cưỡng bức nếu quay quá 4 giây
#define NODE_APPROACH_SPEED    80     // Tốc độ chậm bò vào điểm tiếp cận
#define NODE_TRAVEL_SPEED      150    // Tốc độ chạy dài dải nền sân chính

// ============================================================
//  KIỂU DỮ LIỆU ĐỊNH VỊ (DATA TYPES)
// ============================================================
struct NavEdge {
  uint8_t  toNode;       // ID Node đích đến
  int16_t  headingDeg;   // Hướng di chuyển tuyệt đối (0/90/180/270 độ)
  uint8_t  junctions;    // Số lượng giao điểm trung gian nằm trên đoạn thẳng này
  bool     valid;
};

struct NavNode {
  char     name[8];      // Tên Node ảo (ví dụ: "A", "B", "GOAL")
  NavEdge  edges[MAX_EDGES_PER_NODE];
  uint8_t  edgeCount;
  bool     valid;
};

struct NavPath {
  uint8_t nodes[MAX_PATH_LEN]; // Chuỗi danh sách ID các Node cần đi qua
  uint8_t len;
  bool    valid;
};

struct LocalizerState {
  uint8_t  currentNode;        // Vị trí Node hiện tại
  uint8_t  nextNode;           // Node mục tiêu kế tiếp
  uint8_t  junctionCount;      // Số giao điểm đã vượt qua
  uint8_t  junctionTarget;     // Số giao điểm cần vượt qua để chạm đích
  unsigned long lastJunctionMs;
  bool     atJunction;         
  bool     moving;
};

// ============================================================
//  TURN CONTROLLER - BỘ ĐIỀU HƯỚNG XOAY XE BẰNG MPU
// ============================================================
enum TurnState { TURN_IDLE, TURN_RUNNING, TURN_DONE, TURN_TIMEOUT };

class TurnController {
public:
  TurnState     state      = TURN_IDLE;
  float         targetDeg  = 0;
  float         startYaw   = 0;
  unsigned long startMs    = 0;

  void begin(float absoluteTargetDeg);
  void update();
  bool isDone()    const { return state == TURN_DONE || state == TURN_TIMEOUT; }
  bool isSuccess() const { return state == TURN_DONE; }
};

// --- CÁC BIẾN TOÀN CỤC LIÊN KẾT NGOÀI ---
extern NavNode navNodes[MAX_NODES];
extern uint8_t navNodeCount;
extern TurnController turnCtrl;

// ============================================================
//  MAP BUILDER & NAVIGATION APIS
// ============================================================
uint8_t map_addNode(const char* name);
bool map_addEdge(uint8_t from, uint8_t to, int16_t headingDeg, uint8_t junctions);
bool map_addEdgeBi(uint8_t a, uint8_t b, int16_t headingAtoB, uint8_t junctions);
void map_clear();
NavPath map_findPath(uint8_t startNode, uint8_t goalNode);
const NavEdge* map_getEdge(uint8_t from, uint8_t to);

void nav_setYawRef(float ref);
void nav_followLine(int baseSpeed);
bool junction_detect();
int speedMgr_getSpeed(uint8_t junctionsDone, uint8_t junctionTarget);