#pragma once
#include "protocol.h"
#include <cmath>
const int LEG_CHANNELS[6][3] = {
  { 0,  1,  2},   // Leg 0: Front-Right
  { 3,  4,  5},   // Leg 1: Front-Left
  { 6,  7,  8},   // Leg 2: Mid-Right
  { 9, 10, 11},   // Leg 3: Mid-Left
  {12, 13, 14},   // Leg 4: Rear-Right
  {15, 16, 17},   // Leg 5: Rear-Left
};
const int COXA_DIRECTION[6] = {-1, 1, -1, 1, -1, 1};
static inline bool inGroupA(int leg) { return leg == 0 || leg == 3 || leg == 4; }

// ─────────────────────────────────────────────
// ANGLE LIMITS
// ─────────────────────────────────────────────
const float COXA_MIN  = -35, COXA_MAX  = 35;
const float FEMUR_MIN = -65, FEMUR_MAX = 65;
const float TIBIA_MIN = -80, TIBIA_MAX = 80;

// ─────────────────────────────────────────────
// LEG SEGMENT LENGTHS (mm)
// ─────────────────────────────────────────────
const float L_COXA  = 29.0f;
const float L_FEMUR = 45.0f;
const float L_TIBIA = 75.0f;

// ─────────────────────────────────────────────
struct Foot   { float x, y, z; };
struct Angles { float coxa, femur, tibia; };

static inline float safe_acos(float v) {
  if (v < -1.0f) v = -1.0f;
  if (v >  1.0f) v =  1.0f;
  return acosf(v);
}
static inline float deg(float r) { return r * 57.2957795f; }

Angles inverse_kinematics(float x, float y, float z) {
  float g  = atan2f(y, x);
  float r  = sqrtf(x * x + y * y);
  float rp = r - L_COXA;
  float d  = sqrtf(rp * rp + z * z);

  float dmin = fabsf(L_FEMUR - L_TIBIA);
  float dmax = L_FEMUR + L_TIBIA;
  if (d < dmin) d = dmin;
  if (d > dmax) d = dmax;

  float psi   = atan2f(z, rp);
  float cos_a = (L_FEMUR * L_FEMUR + d * d - L_TIBIA * L_TIBIA) / (2 * L_FEMUR * d);
  float phi   = psi + safe_acos(cos_a);

  float cos_k = (L_FEMUR * L_FEMUR + L_TIBIA * L_TIBIA - d * d) / (2 * L_FEMUR * L_TIBIA);
  float tau   = (float)M_PI - safe_acos(cos_k);

  return { deg(g), deg(phi), deg(tau) };
}

// ─────────────────────────────────────────────
// POSE FOOT POSITIONS (mm)
// ─────────────────────────────────────────────
const Foot REST_FOOT    = {149.00000f, 0.0f,   0.00000f};
const Foot STAND_FOOT   = {124.31917f, 0.0f, -37.642104f};
const Foot COMPACT_FOOT = {125.36059f, 0.0f,  25.94753f};

// ─────────────────────────────────────────────
const float STANCE_X = 124.31917f;


const float LIFT     = 25.0f;
const int   GAIT_FRAMES = 60;

Foot cycle_foot(float phase, float sweep, float turn_amt, float STRIDE, float STANCE_Z) {
  float y, z;
  if (phase < 0.5f) {
    float sp   = phase / 0.5f;
    float ease = (1.0f - cosf((float)M_PI * sp)) / 2.0f;
    y = (STRIDE * 0.5f) - STRIDE * ease;
    z = STANCE_Z;
  } else {
    float sp   = (phase - 0.5f) / 0.5f;
    float ease = (1.0f - cosf((float)M_PI * sp)) / 2.0f;
    y = -(STRIDE * 0.5f) + STRIDE * ease;
    float lift = (1.0f - cosf(2.0f * (float)M_PI * sp)) / 2.0f;
    z = STANCE_Z + LIFT * lift;
  }
  float yt = y * (sweep + turn_amt);
  return { STANCE_X, yt, z };
}

static inline float leg_phase(int leg, float p) {
  if (inGroupA(leg)) return p;
  float q = p + 0.5f;
  return q >= 1.0f ? q - 1.0f : q;
}

void leg_signs(int leg, int translate_dir, int rotate_dir,
               float &sweep, float &turn_amt) {
  sweep    = (translate_dir == 0) ? 0.0f : COXA_DIRECTION[leg] * (float)translate_dir;
  turn_amt = (rotate_dir   == 0) ? 0.0f : (float)rotate_dir;
}

struct Move { int translate; int rotate; };
bool cmd_to_move(char c, Move &m) {
  switch (c) {
    case 'F': m = { 1,  0}; return true;
    case 'B': m = {-1,  0}; return true;
    case 'R': m = { 0,  1}; return true;
    case 'L': m = { 0, -1}; return true;
    case 'G': m = { 1, -1}; return true;
    case 'H': m = { 1,  1}; return true;
    case 'J': m = {-1, -1}; return true;
    case 'K': m = {-1,  1}; return true;
    default:  return false;
  }
}


constexpr uint32_t FRAME_MS = 15;
constexpr uint32_t LEASE_MS = 350;
constexpr float RAIL_WARN = 6.6f, RAIL_TRIP = 6.0f; // servo rail only
constexpr uint32_t LOW_MS = 300;

struct Control {
  Packet goal{};
  bool armed = false;
  uint32_t lastMotion = 0;

  void stopLink() {
    armed = false;
    if (goal.walking()) goal = Packet{'S'};
  }
  void expire(uint32_t now) {
    if (goal.walking() && uint32_t(now-lastMotion)>=LEASE_MS) stopLink();
  }
  void receive(Packet p, uint32_t now) {
    expire(now);
    if (p.action=='X') { stopLink(); return; }
    if (p.action=='T') { if(goal.walking()) goal=Packet{'S'}; return; }
    if (p.action=='S') armed=true;
    if (!armed) return;
    if (p.walking()) lastMotion=now;
    goal=p;
  }
};

// Latch on sustained low readings. Recovery requires a deliberate power cycle.
struct Rail {
  bool low=false, locked=false;
  uint32_t since=0;
  void sample(float v, uint32_t now) {
    if (!std::isfinite(v) || v<RAIL_TRIP) {
      if(!low) { low=true; since=now; }
      if(uint32_t(now-since)>=LOW_MS) locked=true;
    } else low=false;
  }
};

inline float approach(float a,float b,float step) {
  return a<b-step ? a+step : a>b+step ? a-step : b;
}
struct Motion {
  Angles joint[6]{};
  float phase=0, height=38, stride=50;
  bool walking=false;
  // First arm starts at the original rest geometry. Bring up one tripod at
  // a time to avoid asking all 18 joints to lift the chassis simultaneously.
  int startup=0;
  bool starting() const {return startup<60;}
  void startFrame(){
    const bool groupA=startup<30;
    const float t=(startup%30+1)/30.0f;
    for(int i=0;i<6;i++)
      if(inGroupA(i)==groupA) joint[i]={0,20*t,65*t};
    ++startup;
  }

  void frame(const Packet &goal) {
    Move m{};
    walking=goal.walking() && cmd_to_move(goal.action,m);
    if(walking) {
      height=approach(height,goal.height,0.5f);
      stride=approach(stride,goal.stride,1.0f);
    } else phase=0;
    for(int i=0;i<6;i++){
      Foot foot = goal.action=='C'? COMPACT_FOOT :
                  goal.action=='Z'||goal.action=='X'? REST_FOOT : STAND_FOOT;
      if(walking){
        float sweep,turn;
        leg_signs(i,m.translate,m.rotate,sweep,turn);
        foot=cycle_foot(leg_phase(i,phase),sweep,turn,stride,-height);
      }
      Angles a=inverse_kinematics(foot.x,foot.y,foot.z);
      // Limit per-frame joint changes on entry, steering, stop and pose changes.
      auto &j=joint[i];
      j.coxa=approach(j.coxa,fmaxf(COXA_MIN,fminf(COXA_MAX,a.coxa)),3);
      j.femur=approach(j.femur,fmaxf(FEMUR_MIN,fminf(FEMUR_MAX,a.femur)),3);
      j.tibia=approach(j.tibia,fmaxf(TIBIA_MIN,fminf(TIBIA_MAX,a.tibia)),3);
    }
    if(walking) {
      phase+=goal.speed/(100.0f*GAIT_FRAMES);
      if(phase>=1) phase-=1;
    }
  }
};
