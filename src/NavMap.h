#pragma once
#include <Arduino.h>
#include "config/robot_types.h" // Sửa đổi đường dẫn include chuẩn PlatformIO từ gốc src/

// ============================================================
//  NavMap.h — Bản đồ node, tìm đường BFS, định vị, điều hướng
//  NQ Robotics 2026
// ============================================================

extern HardwareSerial MegaSerial;
extern SensorData     sensor;
extern RobotParams    params;
extern float          cf_yaw;
void lcdLine(int row, String s);

// Khai báo liên kết ngoài tránh lỗi biên dịch cục bộ
extern void cmdMove(int vx, int vy, int w);
extern void cmdBrake();

#define MAX_NODES          32
#define MAX_EDGES_PER_NODE  6
#define MAX_PATH_LEN       32

// Ngưỡng cảm biến
#define JUNCTION_LINE_THRESH   0xF0   
#define JUNCTION_DEBOUNCE_MS   400    
#define SLOWDOWN_DIST_MM       250    
#define STOP_DIST_MM           60     
#define TURN_TOLERANCE_DEG     3.0f   
#define TURN_TIMEOUT_MS        4000   
#define NODE_APPROACH_SPEED    80     
#define NODE_TRAVEL_SPEED      150    

struct NavEdge {
  uint8_t  toNode;       
  int16_t  headingDeg;   
  uint8_t  junctions;    
  bool     valid;
};

struct NavNode {
  char     name[8];                      
  NavEdge  edges[MAX_EDGES_PER_NODE];
  uint8_t  edgeCount;
  bool     valid;
};

struct NavPath {
  uint8_t nodes[MAX_PATH_LEN];  
  uint8_t len;
  bool    valid;
};

struct LocalizerState {
  uint8_t  currentNode;        
  uint8_t  nextNode;           
  uint8_t  junctionCount;      
  uint8_t  junctionTarget;     
  unsigned long lastJunctionMs;
  bool     atJunction;         
  bool     moving;
};

extern NavNode navNodes[MAX_NODES];
extern uint8_t navNodeCount;

// ============================================================
//  MAP BUILDER API
// ============================================================
inline uint8_t map_addNode(const char* name) {
  if(navNodeCount >= MAX_NODES) return 0xFF;
  uint8_t id = navNodeCount++;
  strncpy(navNodes[id].name, name, 7);
  navNodes[id].name[7] = 0;
  navNodes[id].edgeCount = 0;
  navNodes[id].valid = true;
  return id;
}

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

inline bool map_addEdgeBi(uint8_t a, uint8_t b, int16_t headingAtoB, uint8_t junctions) {
  bool ok = map_addEdge(a, b, headingAtoB, junctions);
  ok &= map_addEdge(b, a, (headingAtoB + 180) % 360, junctions);
  return ok;
}

inline void map_clear() {
  memset(navNodes, 0, sizeof(navNodes));
  navNodeCount = 0;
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

  uint8_t tmp[MAX_PATH_LEN];
  int     cnt = 0;
  uint8_t cur = goalNode;
  while(cur != 0xFF && cnt < MAX_PATH_LEN) {
    tmp[cnt++] = cur;
    cur = parent[cur];
  }

  for(int i = 0; i < cnt; i++)
    result.nodes[i] = tmp[cnt - 1 - i];
  result.len   = cnt;
  result.valid = true;
  return result;
}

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

    float err = targetDeg - sensor.yaw;
    while(err >  180) err -= 360;
    while(err < -180) err += 360;

    if(fabsf(err) <= TURN_TOLERANCE_DEG) {
      cmdBrake(); 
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

    int w = constrain((int)(err * 1.5f), -100, 100);
    if(abs(w) < 30) w = (w > 0) ? 30 : -30; 

    cmdMove(0, 0, w);
  }

  bool isDone()    const { return state == TURN_DONE || state == TURN_TIMEOUT; }
  bool isSuccess() const { return state == TURN_DONE; }
};

extern TurnController turnCtrl;

inline int speedMgr_getSpeed(uint8_t junctionsDone, uint8_t junctionTarget) {
  int remaining = junctionTarget - junctionsDone;
  int travelSpeed = constrain(params.baseSpeed, 0, params.maxSpeed);
  int approachSpeed = constrain(NODE_APPROACH_SPEED, 0, params.maxSpeed);

  if(remaining > 1) return travelSpeed;
  uint16_t distFront = sensor.dist[0];
  if(distFront < STOP_DIST_MM)    return 0;
  if(distFront < SLOWDOWN_DIST_MM) return approachSpeed;
  return travelSpeed;
}

// ============================================================
//  LINE FOLLOWING với heading correction
// ============================================================
static float _navLineLastErr = 0;
static float _navYawRef      = 0;

inline void nav_setYawRef(float ref) { _navYawRef = ref; _navLineLastErr = 0; }

inline void nav_followLine(int baseSpeed) {
  int speed = constrain(baseSpeed, 0, params.maxSpeed);
  if(speed == 0) { cmdBrake(); return; }

  uint16_t lf = sensor.line[0];
  float lineSteer = 0;
  if(lf > 0) {
    float w=0, t=0;
    for(int i=0; i<8; i++){ int b=(lf>>i)&1; w+=b*(i-3.5f); t+=b; }
    float err = (t > 0) ? w/t : 0;
    lineSteer = params.lineKp * err + params.lineKd * (err - _navLineLastErr);
    _navLineLastErr = err;
  }

  float yawErr   = _navYawRef - sensor.yaw;
  while(yawErr >  180) yawErr -= 360;
  while(yawErr < -180) yawErr += 360;
  float yawSteer = yawErr * 1.2f;

  int w = constrain((int)(lineSteer * 60 + yawSteer), -80, 80);
  cmdMove(0, speed, w);
}

// ============================================================
//  JUNCTION DETECTOR
// ============================================================
static unsigned long _lastJunctionMs = 0;
static bool          _prevAtJunction = false;

inline bool junction_detect() {
  uint16_t lf = sensor.line[0];
  bool atJunc = (lf >= JUNCTION_LINE_THRESH);
  unsigned long now = millis();

  if(atJunc && !_prevAtJunction && (now - _lastJunctionMs > JUNCTION_DEBOUNCE_MS)) {
    _prevAtJunction = true;
    _lastJunctionMs = now;
    return true;  
  }
  if(!atJunc) _prevAtJunction = false;
  return false;
}