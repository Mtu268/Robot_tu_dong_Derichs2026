#pragma once
#include <Arduino.h>
#include "config/robot_types.h"

// ============================================================
//  MAP CONSTANTS & STRUCTS
// ============================================================
#ifndef MAX_NODES
#define MAX_NODES 30
#endif

#ifndef MAX_EDGES_PER_NODE
#define MAX_EDGES_PER_NODE 6
#endif

#ifndef MAX_PATH_LEN
#define MAX_PATH_LEN 20
#endif

#ifndef TURN_TOLERANCE_DEG
#define TURN_TOLERANCE_DEG 1.5f
#endif

#ifndef TURN_TIMEOUT_MS
#define TURN_TIMEOUT_MS 4000
#endif

struct NavEdge {
  uint8_t toNode;
  int16_t headingDeg;
  uint8_t junctions;
  bool valid;
};

struct NavNode {
  const char* name;
  uint8_t edgeCount;
  NavEdge edges[MAX_EDGES_PER_NODE];
};

struct NavPath {
  uint8_t nodes[MAX_PATH_LEN];
  uint8_t len;
  bool valid;
};

// Khai báo liên kết ngoài đến dữ liệu cảm biến và lệnh di chuyển của ESP32 Master
extern SensorData sensor;
extern void cmdBrake();
extern void cmdMove(int vx, int vy, int w);

// ============================================================
//  MAP DATA & INITIALIZER
// ============================================================
extern NavNode navNodes[MAX_NODES];
extern uint8_t navNodeCount;

// Thêm cạnh 1 chiều
inline bool map_addEdge(uint8_t from, uint8_t to, int16_t headingDeg, uint8_t junctions) {
  if(from >= navNodeCount || to >= navNodeCount) return false;
  NavNode& n = navNodes[from];
  if(n.edgeCount >= MAX_EDGES_PER_NODE) return false;
  NavEdge& e = n.edges[n.edgeCount++];
  e.toNode     = to;
  e.headingDeg = headingDeg;
  e.junctions  = junctions;
  e.valid      = true;
  return true;
}

// Thêm cạnh 2 chiều (heading về là (heading + 180) % 360)
inline bool map_addEdgeBi(uint8_t a, uint8_t b, int16_t headingAtoB, uint8_t junctions) {
  bool ok = map_addEdge(a, b, headingAtoB, junctions);
  ok &= map_addEdge(b, a, (headingAtoB + 180) % 360, junctions);
  return ok;
}

// Xóa toàn bộ map
inline void map_clear() {
  memset(navNodes, 0, sizeof(navNodes));
  navNodeCount = 0;
}

// Thêm một node mới vào bản đồ tọa độ ảo
inline uint8_t map_addNode(const char* name) {
  if (navNodeCount >= MAX_NODES) return 255;
  navNodes[navNodeCount].name = name;
  navNodes[navNodeCount].edgeCount = 0;
  return navNodeCount++;
}

// Hàm định nghĩa và kết nối toàn bộ hệ thống sơ đồ sân thi đấu 8x8m
inline void nav_init_arena_map() {
  map_clear();

  // 1. THÊM CÁC NÚT KHÔNG GIAN THỰC TẾ (MM)
  uint8_t idA = map_addNode("A"); // (960, 914)  - Trạm Đỏ cánh trái trên
  uint8_t idB = map_addNode("B"); // (960, 2628) - Trạm Đỏ cánh trái giữa
  uint8_t idC = map_addNode("C"); // (960, 4000) - Giao điểm tâm cánh trái
  uint8_t idD = map_addNode("D"); // (960, 5371) - Trạm Đỏ cánh trái dưới
  uint8_t idE = map_addNode("E"); // (960, 7085) - Trạm Đỏ cánh trái góc dưới

  uint8_t idF = map_addNode("F"); // (4000, 914)  - Trung tâm trên
  uint8_t idG = map_addNode("G"); // (4000, 1828)
  uint8_t idH = map_addNode("H"); // (4000, 2971)
  uint8_t idI = map_addNode("I"); // (4000, 4000) - TÂM SÂN ĐẤU
  uint8_t idJ = map_addNode("J"); // (4000, 5142)
  uint8_t idK = map_addNode("K"); // (4000, 6171)
  uint8_t idL = map_addNode("L"); // (4000, 7085) - Trung tâm dưới

  uint8_t idM = map_addNode("M"); // (7040, 914)  - Trạm Xanh cánh phải trên
  uint8_t idN = map_addNode("N"); // (7040, 2628) - Trạm Xanh cánh phải giữa
  uint8_t idO = map_addNode("O"); // (7040, 4000) - Giao điểm tâm cánh phải
  uint8_t idP = map_addNode("P"); // (7040, 5371) - Trạm Xanh cánh phải dưới
  uint8_t idQ = map_addNode("Q"); // (7040, 7085) - Trạm Xanh cánh phải góc dưới

  // 2. KẾT NỐI ĐƯỜNG CHẠY 2 CHIỀU (Y: 0độ=Bắc, 90độ=Đông, 180độ=Nam, 270độ=Tây)
  // Kết nối Cột biên trái (A <-> B <-> C <-> D <-> E) dọc hướng Nam (180 độ)
  map_addEdgeBi(idA, idB, 180, 0); 
  map_addEdgeBi(idB, idC, 180, 0);
  map_addEdgeBi(idC, idD, 180, 0);
  map_addEdgeBi(idD, idE, 180, 0);

  // Kết nối Cột biên phải (M <-> N <-> O <-> P <-> Q) dọc hướng Nam (180 độ)
  map_addEdgeBi(idM, idN, 180, 0);
  map_addEdgeBi(idN, idO, 180, 0);
  map_addEdgeBi(idO, idP, 180, 0);
  map_addEdgeBi(idP, idQ, 180, 0);

  // Kết nối Cột trục trung tâm dọc (F <-> G <-> H <-> I <-> J <-> K <-> L)
  map_addEdgeBi(idF, idG, 180, 0);
  map_addEdgeBi(idG, idH, 180, 0);
  map_addEdgeBi(idH, idI, 180, 0);
  map_addEdgeBi(idI, idJ, 180, 0);
  map_addEdgeBi(idJ, idK, 180, 0);
  map_addEdgeBi(idK, idL, 180, 0);

  // Kết nối đường ngang xương sống cắt ngang tâm sân (C <-> I <-> O) hướng Đông (90 độ)
  map_addEdgeBi(idC, idI, 90, 1);  
  map_addEdgeBi(idI, idO, 90, 1);  

  Serial.println("[NAV_MAP] Đã khởi tạo thành công sơ đồ sân thi đấu Robocon 8x8m!");
}

// ============================================================
//  BFS PATHFINDING
// ============================================================
inline NavPath map_findPath(uint8_t startNode, uint8_t goalNode) {
  NavPath result;
  result.valid = false;
  result.len   = 0;

  if(startNode == goalNode) {
    result.nodes[0] = startNode;
    result.len  = 1;
    result.valid = true;
    return result;
  }

  // BFS với queue đơn giản
  uint8_t parent[MAX_NODES];
  bool    visited[MAX_NODES];
  uint8_t queue[MAX_NODES];
  memset(parent,  0xFF, sizeof(parent));
  memset(visited, 0,    sizeof(visited));
  int head = 0, tail = 0;

  queue[tail++] = startNode;
  visited[startNode] = true;

  bool found = false;
  while(head < tail && !found) {
    uint8_t cur = queue[head++];
    for(int i = 0; i < navNodes[cur].edgeCount; i++) {
      uint8_t nb = navNodes[cur].edges[i].toNode;
      if(!visited[nb]) {
        visited[nb]  = true;
        parent[nb]   = cur;
        queue[tail++] = nb;
        if(nb == goalNode) { found = true; break; }
      }
    }
  }

  if(!found) return result;

  // Truy vết path ngược
  uint8_t tmp[MAX_PATH_LEN];
  int     cnt = 0;
  uint8_t cur = goalNode;
  while(cur != 0xFF && cnt < MAX_PATH_LEN) {
    tmp[cnt++] = cur;
    cur = parent[cur];
  }

  // Đảo ngược
  for(int i = 0; i < cnt; i++)
    result.nodes[i] = tmp[cnt - 1 - i];
  result.len   = cnt;
  result.valid = true;
  return result;
}

// Tìm edge từ node A đến node B
inline const NavEdge* map_getEdge(uint8_t from, uint8_t to) {
  if(from >= navNodeCount) return nullptr;
  for(int i = 0; i < navNodes[from].edgeCount; i++) {
    if(navNodes[from].edges[i].toNode == to)
      return &navNodes[from].edges[i];
  }
  return nullptr;
}

// ============================================================
//  TURN CONTROLLER
// ============================================================
enum TurnState { TURN_IDLE, TURN_RUNNING, TURN_DONE, TURN_TIMEOUT };

struct TurnController {
  TurnState     state      = TURN_IDLE;
  float         targetDeg  = 0;
  float         startYaw   = 0;
  unsigned long startMs    = 0;

  void begin(float absoluteTargetDeg) {
    targetDeg = absoluteTargetDeg;
    startYaw  = sensor.yaw;
    startMs   = millis();
    state     = TURN_RUNNING;
    Serial.printf("[TURN] Target=%.1f current=%.1f\n", targetDeg, sensor.yaw);
  }

  void update() {
    if(state != TURN_RUNNING) return;

    // Tính lỗi góc (normalize -180..180)
    float err = targetDeg - sensor.yaw;
    while(err >  180) err -= 360;
    while(err < -180) err += 360;

    if(fabsf(err) <= TURN_TOLERANCE_DEG) {
      cmdBrake(); // gọi hàm phanh nội bộ của ESP32 Master để ngắt PID và dập tắt điện áp
      state = TURN_DONE;
      Serial.printf("[TURN] Done, err=%.2f\n", err);
      return;
    }

    if(millis() - startMs > TURN_TIMEOUT_MS) {
      cmdBrake();
      state = TURN_TIMEOUT;
      Serial.println("[TURN] TIMEOUT");
      return;
    }

    // Tốc độ quay tỉ lệ với lỗi
    int w = constrain((int)(err * 1.5f), -100, 100);
    if(abs(w) < 30) w = (w > 0) ? 30 : -30; // tốc độ tối thiểu

    cmdMove(0, 0, w);
  }

  bool isDone() {
    return state == TURN_DONE || state == TURN_TIMEOUT;
  }
};

extern TurnController turnCtrl;