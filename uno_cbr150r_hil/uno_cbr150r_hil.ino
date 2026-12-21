/*
 * uno_cbr150r_hil.ino — Honda CBR150R Go-Kart Phase 1A Hardware-in-the-Loop (HIL) Firmware
 * Target: Arduino Uno (ATmega328P @ 16 MHz)
 *
 * Self-Loopback Wiring (Phase 1A — Uno Only, No Voltage Dividers):
 *   D8  (RPM Square Wave Out)   --->  D2  (INT0 Rising-Edge Tach Input, 1 PPR)
 *   D9  (Wheel Square Wave Out) --->  D3  (INT1 Rising-Edge Hall Input, 4 PPR)
 *   D4  (Optional Fault Button) --->  GND (Tap to cycle fault: NONE->SLIP->HEAT->LOCK)
 *   USB Serial                  --->  Host Browser Web Serial @ 115200 baud (8N1 NDJSON)
 *
 * Protocol Contract (28 Hz NDJSON TX, Newline-Terminated ASCII RX):
 *   TX: {"t":14250,"rpm":8640,"wrpm":462,"gear":3,"thr":0.85,"brk":0.00,"clt":0.00,"str":-0.18,"ect":89.2,"gx":0.42,"gy":-0.78,"flt":0}
 *   RX: MODE:AUTO | MODE:MAN | DRV:<thr>,<brk>,<str>,<gear>[,<clt>] | FLT:NONE|SLIP|HEAT|LOCK | LIM:<rpm> | RST
 */

#include <Arduino.h>
#include <avr/pgmspace.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

// ==================== PINOUT & HARDWARE CONSTANTS ====================
static const uint8_t PIN_RPM_OUT   = 8;   // PORTB bit 0 (PB0)
static const uint8_t PIN_WHL_OUT   = 9;   // PORTB bit 1 (PB1)
static const uint8_t PIN_RPM_IN    = 2;   // INT0
static const uint8_t PIN_WHL_IN    = 3;   // INT1
static const uint8_t PIN_FAULT_BTN = 4;   // INPUT_PULLUP -> GND
static const uint8_t PIN_LED       = LED_BUILTIN;

static const uint8_t  RPM_PPR       = 1;  // 1 crank pulse/rev -> 23.3 to 190.0 Hz
static const uint8_t  WHL_PPR       = 4;  // 4 rear-axle Hall pulses/rev
static const float    DDS_TICK_HZ   = 20000.0f; // Timer2 CTC @ 20 kHz (50 us)
static const float    DDS_SCALE     = 4294967296.0f / DDS_TICK_HZ;

// ==================== VERIFIED CBR150R & KART CONSTANTS ====================
static const float CBR_PRIMARY      = 3.260f; // 75 / 23
static const float CBR_GEARS[7]     = { 0.0f, 3.083f, 1.941f, 1.500f, 1.227f, 1.041f, 0.923f };
static const float CBR_FINAL_DRIVE  = 3.00f;
static const float KART_TIRE_R      = 0.146f; // m (measured CAD rear tire radius)
static const float KART_TIRE_CIRC   = 2.0f * 3.14159265f * KART_TIRE_R;
static const float KART_WHEELBASE   = 1.197f; // m
static const float KART_MASS_KG     = 150.0f;
static const float MAX_STEER_RAD    = 0.5585f; // +/- 32 deg

static const float CBR_IDLE_RPM     = 1400.0f;
static const float CBR_SHIFT_RPM    = 10200.0f;
static const float CBR_DOWN_RPM     = 5200.0f;
static const float CBR_REDLINE_RPM  = 11400.0f;

static const float MAX_ACCEL_G      = 0.88f;
static const float MAX_BRAKE_G      = 0.82f;
static const float MAX_LAT_G        = 1.35f;

// ==================== COMPACT PROGMEM 1.04 KM TRACK PROFILE ====================
// 64 waypoints around the circuit: { steer_cmd (-100..100), target_speed (0.1 m/s) }
// Stored in Flash (128 bytes) to keep ATmega328P SRAM free.
struct TrackPoint {
  int8_t  steerPct;
  uint8_t targetSpdDm;
};

static const uint8_t TRACK_N = 64;
static const TrackPoint TRACK_PROFILE[TRACK_N] PROGMEM = {
  {   0, 185 }, {   0, 190 }, {   0, 190 }, {   0, 190 }, {   2, 190 }, {   4, 188 }, {   5, 180 }, {   8, 150 },
  {  18, 105 }, {  42,  76 }, {  72,  64 }, {  82,  62 }, {  68,  68 }, {  35,  88 }, {  10, 122 }, {   0, 152 },
  {  -6, 165 }, { -18, 148 }, { -42, 112 }, { -55,  96 }, { -32, 108 }, {  18, 118 }, {  48,  98 }, {  38, 104 },
  {   8, 138 }, {   0, 168 }, {   0, 178 }, {  -8, 170 }, { -22, 146 }, { -30, 134 }, { -28, 136 }, { -18, 148 },
  {  -6, 164 }, {   0, 174 }, {  12, 150 }, {  46, 102 }, {  76,  72 }, {  85,  64 }, {  62,  70 }, {  22,  96 },
  {  -8, 126 }, { -46,  92 }, { -74,  68 }, { -65,  72 }, { -28,  98 }, {  -5, 134 }, {   0, 162 }, {   4, 168 },
  {  16, 144 }, {  34, 118 }, {  42, 108 }, {  30, 116 }, {  10, 142 }, {   0, 160 }, { -14, 138 }, { -44,  96 },
  { -66,  76 }, { -54,  82 }, { -24, 108 }, {  -6, 140 }, {   0, 165 }, {   0, 175 }, {   0, 182 }, {   0, 185 }
};

// ==================== FAULT & MODE ENUMS ====================
enum SimMode : uint8_t { MODE_AUTO = 0, MODE_MANUAL = 1 };
enum FaultCode : uint8_t { FLT_NONE = 0, FLT_SLIP = 1, FLT_HEAT = 2, FLT_LOCK = 3 };

// ==================== DDS SQUARE-WAVE GENERATOR STATE ====================
volatile uint32_t ddsRpmPhase = 0;
volatile uint32_t ddsRpmInc   = 0;
volatile uint32_t ddsWhlPhase = 0;
volatile uint32_t ddsWhlInc   = 0;

ISR(TIMER2_COMPA_vect) {
  uint8_t out = PORTB & (uint8_t)~((1 << PB0) | (1 << PB1));
  uint32_t incR = ddsRpmInc;
  if (incR) {
    ddsRpmPhase += incR;
    if (ddsRpmPhase & 0x80000000UL) out |= (1 << PB0);
  }
  uint32_t incW = ddsWhlInc;
  if (incW) {
    ddsWhlPhase += incW;
    if (ddsWhlPhase & 0x80000000UL) out |= (1 << PB1);
  }
  PORTB = out;
}

static void setLoopbackFrequencies(float rpmHz, float whlHz) {
  uint32_t incR = (rpmHz > 0.5f) ? (uint32_t)(rpmHz * DDS_SCALE) : 0UL;
  uint32_t incW = (whlHz > 0.5f) ? (uint32_t)(whlHz * DDS_SCALE) : 0UL;
  noInterrupts();
  ddsRpmInc = incR;
  ddsWhlInc = incW;
  if (incR == 0UL) ddsRpmPhase = 0UL;
  if (incW == 0UL) ddsWhlPhase = 0UL;
  interrupts();
}

// ==================== HARDWARE INTERRUPT TACH / WHEEL DAQ ====================
volatile uint32_t rpmLastUs       = 0;
volatile uint32_t rpmLastPeriodUs = 0;
volatile uint32_t rpmPeriodSumUs  = 0;
volatile uint16_t rpmEdgeCount    = 0;

volatile uint32_t whlLastUs       = 0;
volatile uint32_t whlLastPeriodUs = 0;
volatile uint32_t whlPeriodSumUs  = 0;
volatile uint16_t whlEdgeCount    = 0;

void isrRpmPulse() {
  uint32_t now = micros();
  uint32_t dt  = now - rpmLastUs;
  if (dt >= 2500UL) { // > 2500 us glitch filter (max ~400 Hz -> 24,000 RPM)
    if (rpmLastUs != 0UL && dt < 200000UL) {
      rpmPeriodSumUs += dt;
      rpmEdgeCount++;
      rpmLastPeriodUs = dt;
    }
    rpmLastUs = now;
  }
}

void isrWhlPulse() {
  uint32_t now = micros();
  uint32_t dt  = now - whlLastUs;
  if (dt >= 2500UL) { // > 2500 us glitch filter (max ~400 Hz -> 6,000 WRPM)
    if (whlLastUs != 0UL && dt < 340000UL) {
      whlPeriodSumUs += dt;
      whlEdgeCount++;
      whlLastPeriodUs = dt;
    }
    whlLastUs = now;
  }
}

static float readMeasuredRpm() {
  uint32_t now = micros();
  noInterrupts();
  uint32_t sum   = rpmPeriodSumUs;
  uint16_t cnt   = rpmEdgeCount;
  uint32_t lastT = rpmLastUs;
  uint32_t lastP = rpmLastPeriodUs;
  rpmPeriodSumUs = 0;
  rpmEdgeCount   = 0;
  interrupts();

  if (lastT == 0UL || (now - lastT) > 250000UL) return 0.0f; // < 240 RPM timeout
  uint32_t avgP = (cnt > 0) ? (sum / cnt) : lastP;
  if (avgP == 0UL) return 0.0f;
  return 60000000.0f / ((float)avgP * (float)RPM_PPR);
}

static float readMeasuredWrpm() {
  uint32_t now = micros();
  noInterrupts();
  uint32_t sum   = whlPeriodSumUs;
  uint16_t cnt   = whlEdgeCount;
  uint32_t lastT = whlLastUs;
  uint32_t lastP = whlLastPeriodUs;
  whlPeriodSumUs = 0;
  whlEdgeCount   = 0;
  interrupts();

  if (lastT == 0UL || (now - lastT) > 350000UL) return 0.0f; // < ~43 WRPM (~2.4 km/h) timeout
  uint32_t avgP = (cnt > 0) ? (sum / cnt) : lastP;
  if (avgP == 0UL) return 0.0f;
  return 60000000.0f / ((float)avgP * (float)WHL_PPR);
}

// ==================== SIMULATION STATE ====================
static SimMode   simMode       = MODE_AUTO;
static FaultCode activeFault   = FLT_NONE;
static float     pitLimiterRpm = 0.0f; // 0 = disabled

static float simSpeedMs  = 0.0f;
static float simRpm      = CBR_IDLE_RPM;
static float simWrpm     = 0.0f;
static uint8_t simGear   = 1;
static float simThr      = 0.0f;
static float simBrk      = 0.0f;
static float simClt      = 0.0f;
static float simStr      = 0.0f;
static float simEct      = 82.0f;
static float simGx       = 0.0f;
static float simGy       = 0.0f;
static float lapProgress = 0.0f;
static float shiftCltTimer = 0.0f;

// Manual inputs (from DRV:<thr>,<brk>,<str>,<gear>[,<clt>])
static float   manThr  = 0.0f;
static float   manBrk  = 0.0f;
static float   manStr  = 0.0f;
static uint8_t manGear = 1;
static float   manClt  = 0.0f;

static uint32_t simResetMs     = 0;
static uint32_t lastPhysMs     = 0;
static uint32_t lastTxMs       = 0;
static uint32_t lastBtnCheckMs = 0;
static uint8_t  lastBtnState   = HIGH;

// Serial command line buffer
static char    cmdBuf[64];
static uint8_t cmdLen = 0;

// ==================== CBR150R TORQUE & PHYSICS HELPERS ====================
static float clampf(float v, float lo, float hi) {
  return (v < lo) ? lo : ((v > hi) ? hi : v);
}

// Piecewise-linear CBR150R 149.4cc DOHC torque curve (Peak 12.66 Nm @ 8500, 12.6 kW @ 10500)
static float cbrTorqueNm(float rpm) {
  if (rpm <= 1400.0f) return 7.50f;
  if (rpm < 4000.0f)  return 7.50f + (rpm - 1400.0f) * ((9.40f - 7.50f) / 2600.0f);
  if (rpm < 6500.0f)  return 9.40f + (rpm - 4000.0f) * ((11.20f - 9.40f) / 2500.0f);
  if (rpm < 8500.0f)  return 11.20f + (rpm - 6500.0f) * ((12.66f - 11.20f) / 2000.0f);
  if (rpm < 10500.0f) return 12.66f + (rpm - 8500.0f) * ((11.46f - 12.66f) / 2000.0f);
  if (rpm < 11400.0f) return 11.46f + (rpm - 10500.0f) * ((9.80f - 11.46f) / 900.0f);
  return 0.0f;
}

static void resetSimulation() {
  simResetMs      = millis();
  simSpeedMs      = 0.0f;
  simRpm          = CBR_IDLE_RPM;
  simWrpm         = 0.0f;
  simGear         = 1;
  simThr          = 0.0f;
  simBrk          = 0.0f;
  simClt          = 0.0f;
  simStr          = 0.0f;
  simEct          = 82.0f;
  simGx           = 0.0f;
  simGy           = 0.0f;
  lapProgress     = 0.0f;
  shiftCltTimer   = 0.0f;
  activeFault     = FLT_NONE;
  pitLimiterRpm   = 0.0f;
  manThr          = 0.0f;
  manBrk          = 0.0f;
  manStr          = 0.0f;
  manGear         = 1;
  manClt          = 0.0f;

  noInterrupts();
  rpmLastUs = rpmLastPeriodUs = rpmPeriodSumUs = 0;
  rpmEdgeCount = 0;
  whlLastUs = whlLastPeriodUs = whlPeriodSumUs = 0;
  whlEdgeCount = 0;
  interrupts();
}

static void sampleTrack(float prog, float &outStr, float &outTargetSpdMs) {
  float fIdx = prog * (float)TRACK_N;
  uint8_t i0 = (uint8_t)fIdx % TRACK_N;
  uint8_t i1 = (i0 + 1) % TRACK_N;
  float frac = fIdx - floorf(fIdx);

  TrackPoint p0, p1;
  memcpy_P(&p0, &TRACK_PROFILE[i0], sizeof(TrackPoint));
  memcpy_P(&p1, &TRACK_PROFILE[i1], sizeof(TrackPoint));

  // Smooth steering at current position
  float s0 = (float)p0.steerPct * 0.01f;
  float s1 = (float)p1.steerPct * 0.01f;
  outStr = s0 + (s1 - s0) * frac;

  // Lookahead 3 waypoints (~50 m) for upcoming braking zone
  uint8_t lookIdx = (i0 + 3) % TRACK_N;
  TrackPoint pLook;
  memcpy_P(&pLook, &TRACK_PROFILE[lookIdx], sizeof(TrackPoint));
  float vCur  = (float)p0.targetSpdDm * 0.1f;
  float vLook = (float)pLook.targetSpdDm * 0.1f;
  outTargetSpdMs = (vLook < vCur) ? vLook : vCur;
}

static void stepPhysics(float dt) {
  if (simMode == MODE_AUTO) {
    float strTarget = 0.0f, spdTarget = 16.0f;
    sampleTrack(lapProgress, strTarget, spdTarget);
    simStr += (strTarget - simStr) * clampf(dt * 8.0f, 0.0f, 1.0f);

    float spdErr = spdTarget - simSpeedMs;
    if (spdErr < -0.6f) {
      simThr = 0.0f;
      simBrk = clampf((-spdErr - 0.5f) * 0.28f, 0.15f, 0.95f);
    } else if (spdErr > 0.4f) {
      simThr = clampf(0.55f + spdErr * 0.25f, 0.55f, 1.0f);
      simBrk = 0.0f;
    } else {
      simThr = 0.42f;
      simBrk = 0.0f;
    }
  } else {
    simThr  = manThr;
    simBrk  = manBrk;
    simStr  = manStr;
    simGear = manGear;
  }

  float maxRpm = (pitLimiterRpm > 1400.0f) ? pitLimiterRpm : CBR_REDLINE_RPM;
  float gRatio = (simGear >= 1 && simGear <= 6) ? CBR_GEARS[simGear] : 0.0f;
  float totalRatio = (gRatio > 0.0f) ? (CBR_PRIMARY * gRatio * CBR_FINAL_DRIVE) : 0.0f;

  // Shift clutch pulse decay
  if (shiftCltTimer > 0.0f) {
    shiftCltTimer = max(0.0f, shiftCltTimer - dt);
  }

  // Launch clutch slip below idle lockup speed (~2.5 m/s in 1st gear)
  float wheelRpmTrue = (simSpeedMs / KART_TIRE_CIRC) * 60.0f;
  float coupledRpm   = (totalRatio > 0.0f) ? (wheelRpmTrue * totalRatio) : CBR_IDLE_RPM;
  float launchSlip   = (simGear == 1 && coupledRpm < 3600.0f && simThr > 0.05f)
                       ? clampf((3600.0f - coupledRpm) / 3600.0f, 0.0f, 0.85f)
                       : 0.0f;
  if (simMode == MODE_MANUAL && manClt > 0.01f) {
    simClt = manClt;
  } else if (shiftCltTimer > 0.0f) {
    simClt = clampf(shiftCltTimer / 0.12f, 0.0f, 0.70f);
  } else {
    simClt = launchSlip;
  }

  // Longitudinal dynamics (tractive force vs aero/rolling drag vs rear-only braking)
  float engRpmForTorque = max(CBR_IDLE_RPM, max(coupledRpm, simRpm));
  float tEng = (simRpm < maxRpm) ? (cbrTorqueNm(engRpmForTorque) * simThr) : 0.0f;
  float clutchTransmit = 1.0f - 0.75f * simClt;
  float fDrive = (totalRatio > 0.0f)
                 ? ((tEng * totalRatio * 0.88f * clutchTransmit) / KART_TIRE_R)
                 : 0.0f;
  float aDrive = clampf(fDrive / KART_MASS_KG, 0.0f, MAX_ACCEL_G * 9.81f);
  float aBrake = simBrk * (MAX_BRAKE_G * 9.81f);
  float fDrag  = (0.5f * 1.225f * 0.72f * simSpeedMs * simSpeedMs) + (0.015f * KART_MASS_KG * 9.81f);
  float aDrag  = (simSpeedMs > 0.15f) ? (fDrag / KART_MASS_KG) : 0.0f;
  float aNet   = aDrive - aBrake - aDrag;

  // Hard rev-limiter speed cap in current gear when engaged
  float vGearCap = (totalRatio > 0.0f)
                   ? ((maxRpm / totalRatio) * KART_TIRE_CIRC / 60.0f)
                   : 35.0f;
  simSpeedMs = clampf(simSpeedMs + aNet * dt, 0.0f, 35.0f);
  if (totalRatio > 0.0f && simSpeedMs > vGearCap && simClt < 0.25f) {
    simSpeedMs += (vGearCap - simSpeedMs) * clampf(dt * 10.0f, 0.0f, 1.0f);
    if (aNet > 0.0f) aNet = 0.0f;
  }

  wheelRpmTrue = (simSpeedMs / KART_TIRE_CIRC) * 60.0f;

  // Auto sequential shifting (1..6)
  if (simMode == MODE_AUTO) {
    float checkRpm = wheelRpmTrue * totalRatio;
    if (checkRpm >= CBR_SHIFT_RPM && simGear < 6 && pitLimiterRpm <= 0.0f) {
      simGear++;
      shiftCltTimer = 0.12f;
    } else if (checkRpm <= CBR_DOWN_RPM && simGear > 1 && simBrk > 0.08f) {
      simGear--;
      shiftCltTimer = 0.10f;
    }
    gRatio     = CBR_GEARS[simGear];
    totalRatio = CBR_PRIMARY * gRatio * CBR_FINAL_DRIVE;
  }

  // Engine RPM (coupled to rear axle when clutch engaged, free-rev when clutch pulled or Neutral)
  float targetRpm = CBR_IDLE_RPM;
  if (totalRatio > 0.0f) {
    float freeRevRpm = CBR_IDLE_RPM + simThr * (maxRpm - CBR_IDLE_RPM);
    float lockRpm    = max(CBR_IDLE_RPM, wheelRpmTrue * totalRatio + simThr * 240.0f);
    targetRpm = lockRpm * (1.0f - simClt) + freeRevRpm * simClt;
  } else {
    targetRpm = CBR_IDLE_RPM + simThr * (maxRpm - CBR_IDLE_RPM);
  }
  targetRpm = clampf(targetRpm, CBR_IDLE_RPM, maxRpm);
  simRpm += (targetRpm - simRpm) * clampf(dt * 18.0f, 0.0f, 1.0f);

  // Wheel RPM output before fault injection
  simWrpm = wheelRpmTrue;

  // Fault injection (physical effect on generated pulses & coolant)
  if (activeFault == FLT_SLIP && simThr > 0.15f) {
    simWrpm *= 0.74f; // ~26% slip (>8% pit-wall fault threshold)
  } else if (activeFault == FLT_LOCK && (simBrk > 0.10f || simMode == MODE_AUTO)) {
    simWrpm = 0.0f;   // rear disc locked, 0 pulses on D9->D3
  }

  // G-forces (asymmetric G-G envelope: +0.88g accel, -0.82g brake, +/-1.35g lat)
  simGx = clampf(aNet / 9.81f, -MAX_BRAKE_G, MAX_ACCEL_G);
  float steerAngle = simStr * MAX_STEER_RAD;
  float latAccel   = (simSpeedMs * simSpeedMs * tanf(steerAngle)) / KART_WHEELBASE;
  simGy = clampf(latAccel / 9.81f, -MAX_LAT_G, MAX_LAT_G);

  // Coolant temperature (normal 83-94 C; FLT:HEAT ramps toward 114 C)
  float targetEct = (activeFault == FLT_HEAT) ? 114.0f : (83.5f + simThr * 10.5f);
  simEct += (targetEct - simEct) * dt * ((activeFault == FLT_HEAT) ? 0.55f : 0.18f);

  // Advance lap progress along 1.04 km circuit (scaled 520 m virtual distance to match web twin)
  lapProgress += (simSpeedMs * dt) / 520.0f;
  if (lapProgress >= 1.0f) lapProgress -= floorf(lapProgress);

  // Drive physical loopback square waves on D8 (RPM) and D9 (Wheel)
  float fRpm = (simRpm / 60.0f) * (float)RPM_PPR;
  float fWhl = (simWrpm / 60.0f) * (float)WHL_PPR;
  setLoopbackFrequencies(fRpm, fWhl);
}

// ==================== COMMAND PARSER (BROWSER -> UNO) ====================
static void processCommand(char *line) {
  // Trim trailing whitespace
  size_t len = strlen(line);
  while (len > 0 && (line[len - 1] == '\r' || line[len - 1] == '\n' || line[len - 1] == ' ')) {
    line[--len] = '\0';
  }
  if (len == 0) return;

  if (strcmp(line, "MODE:AUTO") == 0) {
    simMode = MODE_AUTO;
  } else if (strcmp(line, "MODE:MAN") == 0) {
    simMode = MODE_MANUAL;
    manGear = simGear;
  } else if (strncmp(line, "DRV:", 4) == 0) {
    // Format: DRV:<thr>,<brk>,<str>,<gear>[,<clt>]
    char *p = line + 4;
    char *tok = strtok(p, ",");
    if (tok) manThr = clampf((float)atof(tok), 0.0f, 1.0f);
    tok = strtok(NULL, ",");
    if (tok) manBrk = clampf((float)atof(tok), 0.0f, 1.0f);
    tok = strtok(NULL, ",");
    if (tok) manStr = clampf((float)atof(tok), -1.0f, 1.0f);
    tok = strtok(NULL, ",");
    if (tok) {
      int g = atoi(tok);
      manGear = (uint8_t)((g < 0) ? 0 : ((g > 6) ? 6 : g));
    }
    tok = strtok(NULL, ",");
    manClt = tok ? clampf((float)atof(tok), 0.0f, 1.0f) : 0.0f;
    simMode = MODE_MANUAL;
  } else if (strcmp(line, "FLT:NONE") == 0) {
    activeFault = FLT_NONE;
  } else if (strcmp(line, "FLT:SLIP") == 0) {
    activeFault = FLT_SLIP;
  } else if (strcmp(line, "FLT:HEAT") == 0) {
    activeFault = FLT_HEAT;
  } else if (strcmp(line, "FLT:LOCK") == 0) {
    activeFault = FLT_LOCK;
  } else if (strncmp(line, "LIM:", 4) == 0) {
    int lim = atoi(line + 4);
    pitLimiterRpm = (lim > 1400) ? (float)lim : 0.0f;
  } else if (strcmp(line, "RST") == 0) {
    resetSimulation();
  }
}

static void pollSerialCommands() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (cmdLen > 0) {
        cmdBuf[cmdLen] = '\0';
        processCommand(cmdBuf);
        cmdLen = 0;
      }
    } else if (cmdLen < (sizeof(cmdBuf) - 1)) {
      cmdBuf[cmdLen++] = c;
    }
  }
}

// ==================== FIXED-POINT NDJSON FORMATTER (NO %f NEEDED ON AVR) ====================
static void fmtSignedDec2(char *out, float val) {
  int32_t scaled = (int32_t)lroundf(val * 100.0f);
  size_t cap = 12;
  if (scaled < 0) {
    *out++ = '-';
    cap--;
    scaled = -scaled;
  }
  int32_t whole = scaled / 100;
  int32_t frac  = scaled % 100;
  snprintf(out, cap, "%ld.%02ld", (long)whole, (long)frac);
}

static void fmtSignedDec1(char *out, float val) {
  int32_t scaled = (int32_t)lroundf(val * 10.0f);
  size_t cap = 12;
  if (scaled < 0) {
    *out++ = '-';
    cap--;
    scaled = -scaled;
  }
  int32_t whole = scaled / 10;
  int32_t frac  = scaled % 10;
  snprintf(out, cap, "%ld.%ld", (long)whole, (long)frac);
}

static void emitTelemetryPacket(uint32_t nowMs) {
  // Measure physical pulse frequencies arriving via D8->D2 (INT0) and D9->D3 (INT1)
  long measRpm  = lroundf(readMeasuredRpm());
  long measWrpm = lroundf(readMeasuredWrpm());

  char sThr[12], sBrk[12], sClt[12], sStr[12], sEct[12], sGx[12], sGy[12];
  fmtSignedDec2(sThr, simThr);
  fmtSignedDec2(sBrk, simBrk);
  fmtSignedDec2(sClt, simClt);
  fmtSignedDec2(sStr, simStr);
  fmtSignedDec1(sEct, simEct);
  fmtSignedDec2(sGx,  simGx);
  fmtSignedDec2(sGy,  simGy);

  char line[160];
  snprintf(
    line, sizeof(line),
    "{\"t\":%lu,\"rpm\":%ld,\"wrpm\":%ld,\"gear\":%u,\"thr\":%s,\"brk\":%s,\"clt\":%s,\"str\":%s,\"ect\":%s,\"gx\":%s,\"gy\":%s,\"flt\":%u}",
    (unsigned long)(nowMs - simResetMs),
    measRpm,
    measWrpm,
    (unsigned int)simGear,
    sThr, sBrk, sClt, sStr, sEct, sGx, sGy,
    (unsigned int)activeFault
  );
  Serial.println(line);
}

// ==================== SETUP & MAIN LOOP ====================
void setup() {
  pinMode(PIN_RPM_OUT,   OUTPUT);
  pinMode(PIN_WHL_OUT,   OUTPUT);
  pinMode(PIN_RPM_IN,    INPUT_PULLUP);
  pinMode(PIN_WHL_IN,    INPUT_PULLUP);
  pinMode(PIN_FAULT_BTN, INPUT_PULLUP);
  pinMode(PIN_LED,       OUTPUT);

  digitalWrite(PIN_RPM_OUT, LOW);
  digitalWrite(PIN_WHL_OUT, LOW);
  digitalWrite(PIN_LED, LOW);

  Serial.begin(115200);

  // Configure Timer2 in CTC mode @ 20 kHz (16 MHz / (8 * (99 + 1)) = 20,000 Hz)
  noInterrupts();
  TCCR2A = (1 << WGM21);
  TCCR2B = (1 << CS21);
  TCNT2  = 0;
  OCR2A  = 99;
  TIMSK2 = (1 << OCIE2A);
  interrupts();

  // Attach hardware interrupts for self-loopback measurement
  attachInterrupt(digitalPinToInterrupt(PIN_RPM_IN), isrRpmPulse, RISING);
  attachInterrupt(digitalPinToInterrupt(PIN_WHL_IN), isrWhlPulse, RISING);

  resetSimulation();
  lastPhysMs = millis();
  lastTxMs   = lastPhysMs;
}

void loop() {
  pollSerialCommands();

  uint32_t nowMs = millis();

  // Optional bench fault trigger button on D4 -> GND (debounced cycle)
  if ((nowMs - lastBtnCheckMs) >= 35UL) {
    lastBtnCheckMs = nowMs;
    uint8_t btn = digitalRead(PIN_FAULT_BTN);
    if (lastBtnState == HIGH && btn == LOW) {
      activeFault = (FaultCode)((((uint8_t)activeFault) + 1) % 4);
    }
    lastBtnState = btn;
    digitalWrite(PIN_LED, (activeFault != FLT_NONE) ? HIGH : LOW);
  }

  // Fixed-rate 100 Hz (10 ms) physics & loopback DDS frequency update
  if ((nowMs - lastPhysMs) >= 10UL) {
    float dt = (float)(nowMs - lastPhysMs) * 0.001f;
    if (dt > 0.05f) dt = 0.05f;
    lastPhysMs = nowMs;
    stepPhysics(dt);
  }

  // 28 Hz (36 ms) NDJSON telemetry stream to Web Serial pit wall
  if ((nowMs - lastTxMs) >= 36UL) {
    lastTxMs = nowMs;
    emitTelemetryPacket(nowMs);
  }
}
