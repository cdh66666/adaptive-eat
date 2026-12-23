/*
 * ============================================================================
 * AdaptiveEat V2.2 (2S Minimal Edition) - ESP32-C3 SuperMini Firmware
 * ============================================================================
 * Hardware Pinout (per 逐根接线清单_辅助进食_V2.2极简2S版.pdf):
 *   - MCU:          ESP32-C3 SuperMini (USB CDC Serial @ 115200 bps)
 *   - Servo UART1:  RX = GPIO20 (Lygion U2 RX), TX = GPIO21 (Lygion U2 TX), 1Mbps
 *   - Dual MPU6050: I2C SDA = GPIO8, SCL = GPIO9 (400 kHz)
 *                     MPU-A (Spoon / 勺座):   0x68 (AD0 -> GND)
 *                     MPU-B (Forearm / 前臂): 0x69 (AD0 -> 3V3)
 *   - Pause Switch: GPIO7 (INPUT_PULLUP, LOW = PAUSE/BRAKE, HIGH = RUN)
 *   - Servos (Feetech STS3215 / C046):
 *                     ID 1 = Elbow flexion/extension (肘部屈伸)
 *                     ID 2 = Forearm rotation        (前臂旋转)
 *                     ID 3 = Wrist pitch / leveling  (腕部抬落保平)
 *
 * Key Safety & Contract Features:
 *   1. Zero external library dependencies (native Wire + HardwareSerial + STS protocol)
 *   2. Starts with torque off. With valid teach data and feedback, starts feeding
 *      after 5 unpaused seconds from boot and after each completed cycle.
 *   3. Soft limits (clamp), low-speed ramp (200 steps/s), torque limit (40% default),
 *      and overload auto-unload (>0.5s continuous overload).
 *   4. Hardware pause button (GPIO7): active brake to current position on press,
 *      50ms debounce + smooth resume from actual position on release.
 *   5. Built-in Serial CLI & CSV telemetry logger for contract comparison (OFF vs ON).
 * ============================================================================
 */

#include <Arduino.h>
#include <Preferences.h>

struct ImuState;
#include <Wire.h>
bool stopLocked = false, stopVerified = false, stopSaved = false;
bool setStopLock(bool locked);
static int fault153[5]={};
static int rawElbow153=0,lo153=-1,hi153=-1;
static uint32_t seen153=0,limitsAt153=0;
static bool valid153=false;
static void displayPoll153();
#include "wifi_portal.h"

// -------------------- Pin Definitions --------------------
static constexpr int PIN_I2C_SDA   = 8;
static constexpr int PIN_I2C_SCL   = 9;
static constexpr int PIN_SERVO_RX  = 20;
static constexpr int PIN_SERVO_TX  = 21;
static constexpr int PIN_PAUSE_BTN = 7;

// -------------------- I2C & Servo Constants --------------------
static constexpr uint8_t MPU_SPOON_ADDR   = 0x68; // MPU-A (AD0 -> GND)
static constexpr uint8_t MPU_FOREARM_ADDR = 0x69; // MPU-B (AD0 -> 3V3)

static constexpr uint32_t SERVO_BAUD = 1000000;
static constexpr uint8_t  SERVO_IDS[3] = {1, 2, 3}; // 1=Elbow, 2=Forearm, 3=Wrist

// Feetech STS3215 / SMS_STS Control Table Registers
static constexpr uint8_t REG_ID            = 5;
static constexpr uint8_t REG_TORQUE_LIMIT  = 48; // 2 bytes RAM torque limit (0..1000)
static constexpr uint8_t REG_TORQUE_ENABLE = 40; // 1 byte (0=OFF, 1=ON, 128=set midpoint 2048)
static constexpr uint8_t REG_ACC           = 41; // 1 byte
static constexpr uint8_t REG_GOAL_POS      = 42; // 2 bytes, signed multi-turn in this assembly
static constexpr uint8_t REG_GOAL_TIME     = 44; // 2 bytes
static constexpr uint8_t REG_GOAL_SPEED    = 46; // 2 bytes (steps/s)
static constexpr uint8_t REG_LOCK          = 55; // 1 byte (0=unlock EEPROM, 1=lock)
static constexpr uint8_t REG_PRESENT_POS   = 56; // 2 bytes
static constexpr uint8_t REG_PRESENT_LOAD  = 60; // 2 bytes (bit10=dir, bits0..9=0..1000)
static constexpr uint8_t REG_PRESENT_VOLT  = 62; // 1 byte (0.1V)
static constexpr uint8_t REG_PRESENT_TEMP  = 63; // 1 byte (degC)
static constexpr uint8_t REG_PHASE         = 18;
static constexpr uint8_t REG_MODE          = 33;
static constexpr uint8_t REG_LIMITS        = 9;
static constexpr uint8_t ID1_PHASE_MULTI   = 0x10;
static constexpr uint8_t ID1_MODE_POSITION = 0;
static constexpr uint16_t ID1_MULTI_MIN    = 0;
static constexpr uint16_t ID1_MULTI_MAX    = 28672; // Validated STS3215 multi-turn window.

// -------------------- Control & Safety Parameters --------------------
struct AxisConfig {
  uint8_t id;
  const char* name;
  int16_t minPos;      // Soft limit min (signed multi-turn position)
  int16_t maxPos;      // Soft limit max (signed multi-turn position)
  int16_t neutralPos;  // Reference neutral position (signed multi-turn position)
  float   sign;        // +1.0 or -1.0 direction multiplier
  float   gain;        // deg -> steps (4096/360 = 11.3778)
};

// Default conservative soft limits (calibrate with real stops via CLI `lim`)
// Measured ID2 gear ratio from +-300 step sys-id: 385 steps / 9.6 deg = 39.8 steps/deg (~3.5:1)
AxisConfig axes[3] = {
  {1, "Elbow",   1400, 2700, 2048,  1.0f, 35.0f},
  {2, "Forearm", -500, 4600, 2048,  1.0f, 39.8f},
  {3, "Wrist",    400, 3750, 2048, -1.0f, 16.0f},
};

Preferences axisPrefs;
static constexpr char     AXIS_PREFS_NAMESPACE[] = "axis-cal";
static constexpr uint16_t AXIS_PREFS_VERSION       = 1;

void loadAxisCalibration() {
  axisPrefs.begin(AXIS_PREFS_NAMESPACE, true);
  const uint16_t version = axisPrefs.getUShort("ver", 0);
  if (version == AXIS_PREFS_VERSION) {
    bool valid = true;
    for (int i = 0; i < 3; ++i) {
      char minKey[6], maxKey[6], neutralKey[6];
      snprintf(minKey, sizeof(minKey), "min%d", i + 1);
      snprintf(maxKey, sizeof(maxKey), "max%d", i + 1);
      snprintf(neutralKey, sizeof(neutralKey), "neu%d", i + 1);
      const int16_t minPos = (int16_t)axisPrefs.getInt(minKey, axes[i].minPos);
      const int16_t maxPos = (int16_t)axisPrefs.getInt(maxKey, axes[i].maxPos);
      const int16_t neutralPos = (int16_t)axisPrefs.getInt(neutralKey, axes[i].neutralPos);
      if (minPos >= maxPos) {
        valid = false;
        break;
      }
      axes[i].minPos = minPos;
      axes[i].maxPos = maxPos;
      axes[i].neutralPos = neutralPos;
    }
    if (valid) {
      Serial.println("[CAL] Loaded saved axis limits and neutral points from NVS.");
    } else {
      Serial.println("[CAL] Saved axis calibration is invalid; keeping defaults.");
    }
  }
  axisPrefs.end();
}

bool saveAxisCalibration() {
  if (!axisPrefs.begin(AXIS_PREFS_NAMESPACE, false)) return false;
  bool ok = (axisPrefs.putUShort("ver", AXIS_PREFS_VERSION) > 0);
  for (int i = 0; i < 3; ++i) {
    char minKey[6], maxKey[6], neutralKey[6];
    snprintf(minKey, sizeof(minKey), "min%d", i + 1);
    snprintf(maxKey, sizeof(maxKey), "max%d", i + 1);
    snprintf(neutralKey, sizeof(neutralKey), "neu%d", i + 1);
    ok = ok && (axisPrefs.putInt(minKey, axes[i].minPos) > 0);
    ok = ok && (axisPrefs.putInt(maxKey, axes[i].maxPos) > 0);
    ok = ok && (axisPrefs.putInt(neutralKey, axes[i].neutralPos) > 0);
  }
  axisPrefs.end();
  return ok;
}

static constexpr uint16_t DEFAULT_SPEED_STEPS_S = 4000; // Max snappy balancing speed
static constexpr uint8_t  DEFAULT_ACC           = 250;  // Crisp high-accel response for leveling
static constexpr uint16_t DEFAULT_TORQUE_LIMIT  = 850;  // 85% torque (0..1000)
static constexpr uint16_t LEVEL_SPEED_DEFAULT   = 3000; // Forearm standby leveling speed (steps/s)
static constexpr uint8_t  LEVEL_ASSIST_DEFAULT  = 95;   // MPU leveling assist gain (%)
static constexpr uint16_t ELBOW_TORQUE_LIMIT    = 200;  // 20% ultra-compliant torque (hand always bends freely, zero lock)
static constexpr uint16_t OVERLOAD_THRESHOLD    = 950;  // 95% sustained load triggers safety timer
static constexpr uint32_t OVERLOAD_TIMEOUT_MS   = 600;  // >0.6s stall -> auto disarm

// -------------------- MPU6050 Driver (Zero Dependency) --------------------
struct ImuState {
  uint8_t addr;
  bool    online = false;
  bool    initialized = false;
  float   roll   = 0.0f; // deg
  float   pitch  = 0.0f; // deg
  float   rollZero  = 0.0f;
  float   pitchZero = 0.0f;
  float   rollFilt  = 0.0f;
  float   pitchFilt = 0.0f;
  float   rollRate  = 0.0f; // deg/s filtered gyro rate (trend detection)
  float   pitchRate = 0.0f; // deg/s filtered gyro rate (trend detection)
  float   yawRate   = 0.0f; // deg/s filtered horizontal yaw gyro rate (gz)
  float   gzBias    = 0.0f; // deg/s static gz bias calibrated in cal
};

ImuState mpuSpoon   {MPU_SPOON_ADDR};
ImuState mpuForearm {MPU_FOREARM_ADDR};

bool mpuInit(ImuState& imu) {
  Wire.beginTransmission(imu.addr);
  if (Wire.endTransmission() != 0) {
    imu.online = false;
    return false;
  }
  // Wake up MPU6050 (PWR_MGMT_1 = 0x6B -> 0x00)
  Wire.beginTransmission(imu.addr);
  Wire.write(0x6B);
  Wire.write(0x00);
  Wire.endTransmission();

  // DLPF config = 0x03 (~44 Hz hardware low-pass filter for fast leveling response)
  Wire.beginTransmission(imu.addr);
  Wire.write(0x1A);
  Wire.write(0x03);
  Wire.endTransmission();

  // Gyro ±500 deg/s (0x1B -> 0x08), Accel ±4g (0x1C -> 0x08)
  Wire.beginTransmission(imu.addr);
  Wire.write(0x1B);
  Wire.write(0x08);
  Wire.endTransmission();

  Wire.beginTransmission(imu.addr);
  Wire.write(0x1C);
  Wire.write(0x08);
  Wire.endTransmission();

  imu.online = true;
  return true;
}

static float wrap180(float deg) {
  while (deg > 180.0f)  deg -= 360.0f;
  while (deg < -180.0f) deg += 360.0f;
  return deg;
}

bool mpuUpdate(ImuState& imu, float dt) {
  if (!imu.online) return false;
  Wire.beginTransmission(imu.addr);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)imu.addr, 14) != 14) return false;

  int16_t ax = (Wire.read() << 8) | Wire.read();
  int16_t ay = (Wire.read() << 8) | Wire.read();
  int16_t az = (Wire.read() << 8) | Wire.read();
  (void)((Wire.read() << 8) | Wire.read()); // temp
  int16_t gx = (Wire.read() << 8) | Wire.read();
  int16_t gy = (Wire.read() << 8) | Wire.read();
  int16_t gz = (Wire.read() << 8) | Wire.read();
  if (ax == 0 && ay == 0 && az == 0) return false;

  float fax = ax / 8192.0f;
  float fay = ay / 8192.0f;
  float faz = az / 8192.0f;
  float fgx = gx / 65.5f; // deg/s
  float fgy = gy / 65.5f;
  float fgz = (gz / 65.5f) - imu.gzBias;

  float accRoll  = atan2f(fay, faz) * 57.29578f;
  float accPitch = atan2f(-fax, sqrtf(fay * fay + faz * faz)) * 57.29578f;

  // Clamp dt so USB CDC / NVS flash stalls never corrupt gyro integration
  if (dt <= 0.0f || dt > 0.05f) dt = 0.01f;

  if (!imu.initialized) {
    imu.roll = accRoll;
    imu.pitch = accPitch;
    imu.initialized = true;
  } else {
    // Complementary filter (0.96 gyro + 0.04 accel) with +-180 wrap for upside-down MPUs
    float pitchGyro = (faz < 0.0f) ? -fgy : fgy;
    float rollPred  = wrap180(imu.roll  + fgx * dt);
    float pitchPred = wrap180(imu.pitch + pitchGyro * dt);
    imu.roll  = wrap180(rollPred  + 0.04f * wrap180(accRoll  - rollPred));
    imu.pitch = wrap180(pitchPred + 0.04f * wrap180(accPitch - pitchPred));
  }

  // Anti-tremor EMA smoothing (ultra-low lag + fast leveling response)
  float rRel = wrap180(imu.roll  - imu.rollZero);
  float pRel = wrap180(imu.pitch - imu.pitchZero);
  imu.rollFilt  += 0.78f * (rRel - imu.rollFilt);
  imu.pitchFilt += 0.78f * (pRel - imu.pitchFilt);
  // Filtered angular velocity (deg/s) for rotation-trend & horizontal yaw assist
  imu.rollRate  += 0.55f * (fgx - imu.rollRate);
  imu.pitchRate += 0.55f * (fgy - imu.pitchRate);
  imu.yawRate   += 0.25f * (fgz - imu.yawRate);
  return true;
}

// -------------------- Native Feetech STS3215 Protocol --------------------
HardwareSerial ServoBus(1);

uint8_t stsChecksum(const uint8_t* buf, size_t len) {
  uint16_t sum = 0;
  for (size_t i = 2; i < len; ++i) sum += buf[i];
  return (uint8_t)(~sum & 0xFF);
}

void stsFlushRx() {
  while (ServoBus.available()) ServoBus.read();
}

void stsWriteBytes(uint8_t id, uint8_t reg, const uint8_t* data, uint8_t count) {
  if (stopLocked && !(reg == REG_TORQUE_ENABLE && count == 1 && data[0] == 0)) return;
  uint8_t pkt[20];
  pkt[0] = 0xFF;
  pkt[1] = 0xFF;
  pkt[2] = id;
  pkt[3] = count + 3; // length = reg + data + instruction + checksum
  pkt[4] = 0x03;      // INST_WRITE
  pkt[5] = reg;
  for (uint8_t i = 0; i < count; ++i) pkt[6 + i] = data[i];
  pkt[6 + count] = stsChecksum(pkt, 6 + count);
  stsFlushRx();
  ServoBus.write(pkt, 7 + count);
  ServoBus.flush();
  delayMicroseconds(800); // wait for half-duplex servo status reply to avoid bus collision
  stsFlushRx();
}

bool stsReadBytes(uint8_t id, uint8_t reg, uint8_t count, uint8_t* out, uint16_t timeoutMs = 8) {
  uint8_t pkt[8] = {0xFF, 0xFF, id, 4, 0x02, reg, count, 0};
  pkt[7] = stsChecksum(pkt, 7);
  stsFlushRx();
  ServoBus.write(pkt, 8);
  ServoBus.flush();

  uint32_t t0 = millis();
  uint8_t rx[32];
  size_t idx = 0;
  size_t expected = 6 + count;
  while (millis() - t0 < timeoutMs && idx < expected) {
    if (ServoBus.available()) {
      uint8_t b = ServoBus.read();
      if (idx == 0 && b != 0xFF) continue;
      if (idx == 1 && b != 0xFF) { idx = 0; continue; }
      rx[idx++] = b;
    }
  }
  if (idx < expected) return false;
  if (rx[2] != id) return false;
  uint8_t cs = stsChecksum(rx, expected - 1);
  if (cs != rx[expected - 1]) return false;
  for (uint8_t i = 0; i < count; ++i) out[i] = rx[5 + i];
  return true;
}

bool id1MultiReady153() {
  uint8_t phase = 0, mode = 0, limits[4] = {};
  if (!stsReadBytes(1, REG_PHASE, 1, &phase) ||
      !stsReadBytes(1, REG_MODE, 1, &mode) ||
      !stsReadBytes(1, REG_LIMITS, 4, limits)) return false;
  lo153 = limits[0] + 256 * limits[1];
  hi153 = limits[2] + 256 * limits[3];
  limitsAt153 = millis();
  return (phase & ID1_PHASE_MULTI) && mode == ID1_MODE_POSITION &&
         lo153 == ID1_MULTI_MIN && hi153 == ID1_MULTI_MAX;
}

bool stsPing(uint8_t id) {
  uint8_t pkt[6] = {0xFF, 0xFF, id, 2, 0x01, 0};
  pkt[5] = stsChecksum(pkt, 5);
  stsFlushRx();
  ServoBus.write(pkt, 6);
  ServoBus.flush();
  uint32_t t0 = millis();
  uint8_t rx[6];
  size_t idx = 0;
  while (millis() - t0 < 8 && idx < 6) {
    if (ServoBus.available()) {
      uint8_t b = ServoBus.read();
      if (idx == 0 && b != 0xFF) continue;
      if (idx == 1 && b != 0xFF) { idx = 0; continue; }
      rx[idx++] = b;
    }
  }
  return (idx == 6 && rx[2] == id && stsChecksum(rx, 5) == rx[5]);
}

void stsSetTorqueEnable(uint8_t id, bool enable) {
  uint8_t v = enable ? 1 : 0;
  stsWriteBytes(id, REG_TORQUE_ENABLE, &v, 1);
}

void stsSetTorqueLimit(uint8_t id, uint16_t limit) {
  uint8_t d[2] = {(uint8_t)(limit & 0xFF), (uint8_t)((limit >> 8) & 0xFF)};
  stsWriteBytes(id, REG_TORQUE_LIMIT, d, 2);
}

void stsMove(uint8_t id, int16_t pos, uint16_t speed = DEFAULT_SPEED_STEPS_S, uint8_t acc = DEFAULT_ACC) {
  if (pos < -32766) pos = -32766;
  if (pos >  32766) pos =  32766;
  // Feetech STS3215 uses SIGN-MAGNITUDE (bit 15 = negative sign, bits 0..14 = magnitude)
  uint16_t wirePos = (pos < 0) ? (uint16_t)((-pos) | 0x8000) : (uint16_t)pos;
  uint8_t d[7] = {
    acc,
    (uint8_t)(wirePos & 0xFF), (uint8_t)((wirePos >> 8) & 0xFF),
    0, 0,                    // time = 0 (use speed)
    (uint8_t)(speed & 0xFF), (uint8_t)((speed >> 8) & 0xFF)
  };
  stsWriteBytes(id, REG_ACC, d, 7);
}

bool stsReadFeedback(uint8_t id, int16_t& pos, uint16_t& loadAbs, float& volt, uint8_t& temp, int16_t* loadSignedOut = nullptr) {
  uint8_t buf[8];
  if (!stsReadBytes(id, REG_PRESENT_POS, 8, buf)) {if(id==1)valid153=false;return false;}
  uint16_t rawPos = (uint16_t)(buf[0] | (buf[1] << 8));
  // Decode STS3215 SIGN-MAGNITUDE position cleanly
  pos = (rawPos & 0x8000) ? -(int16_t)(rawPos & 0x7FFF) : (int16_t)rawPos;
  if(id==1){rawElbow153=pos;seen153=millis();valid153=true;}
  uint16_t rawLoad = (uint16_t)(buf[4] | (buf[5] << 8));
  loadAbs = rawLoad & 0x03FF; // magnitude 0..1000
  if (loadSignedOut) {
    *loadSignedOut = (rawLoad & 0x0400) ? -(int16_t)loadAbs : (int16_t)loadAbs;
  }
  volt = buf[6] * 0.1f;
  temp = buf[7];
  return true;
}

bool stsChangeId(uint8_t oldId, uint8_t newId) {
  if (!stsPing(oldId)) return false;
  uint8_t unlock = 0, lock = 1;
  stsWriteBytes(oldId, REG_LOCK, &unlock, 1);
  delay(20);
  stsWriteBytes(oldId, REG_ID, &newId, 1);
  delay(50);
  stsWriteBytes(newId, REG_LOCK, &lock, 1);
  delay(20);
  return stsPing(newId);
}

// -------------------- System State --------------------
bool     gArmed         = false;  // Starts DISARMED for bench safety
bool     gPaused        = false;
bool     gBtnStable     = HIGH;   // Debounced steady level for latching button edge-toggle
bool     gLastBtnRaw    = HIGH;
uint32_t gBtnChangeMs   = 0;
uint32_t gPauseStartedMs = 0;
constexpr uint32_t EAT_WAIT_MS = 5000;
bool gEatWaiting = false;
uint32_t gEatWaitStart = 0;
bool gLevelArmed = false;
uint32_t gLastLevelRetryMs = 0;
uint16_t gEatSpeed     = 560;  // Elbow feeding speed (steps/s)
uint16_t gLevelSpeed   = LEVEL_SPEED_DEFAULT; // Forearm leveling speed (steps/s)
uint8_t  gScoopPullPct = 45;   // Elbow inward pull % after scoop dip
uint8_t  gAssistPct    = LEVEL_ASSIST_DEFAULT; // MPU leveling assist gain %
uint8_t  gTorquePct    = 85;   // Servo max torque %
uint8_t  gWaitSec      = 5;    // Unused in click-to-eat mode (kept for compat)
float    gWristPitchLPF = 0.0f; // Extra low-pass filter on spoon pitch to kill wrist jitter
float    gWristPitchSmooth = 0.0f;     // Critically damped wrist pitch estimate
float    gWristPitchSmoothRate = 0.0f; // Derivative state for the wrist pitch estimate
float    gForeRollLPF   = 0.0f; // Extra low-pass filter on forearm roll to kill forearm jitter
float    gSpoonRollLPF  = 0.0f; // Extra low-pass filter on spoon roll to kill forearm jitter
bool     gCsvLog        = false;
bool     gStreamStatus  = true;
uint16_t gManualTorqueLimit[3] = {DEFAULT_TORQUE_LIMIT, DEFAULT_TORQUE_LIMIT, DEFAULT_TORQUE_LIMIT};

int16_t  gPresentPos[3] = {2048, 2048, 2048};
int16_t  gTargetPos[3]  = {2048, 2048, 2048};
uint16_t gLoadAbs[3]    = {0, 0, 0};
int16_t  gLoadSigned[3] = {0, 0, 0};
float    gElbowLoadFilt = 0.0f;
uint32_t gOverloadStart[3] = {0, 0, 0};
bool     gServoOnline[3] = {false, false, false};
float    gRollInt        = 0.0f; // Closed-loop leveling integral for ID2 (deg)
float    gPitchInt       = 0.0f; // Closed-loop leveling integral for ID3 (deg)
float    gElbowTarget    = 2048.0f; // Horizontal yaw pulse target for ID1 (steps)
bool     gElbowPulseActive     = false;
uint32_t gElbowPulseEndMs      = 0;
uint32_t gElbowCooldownUntilMs = 0;

// Fixed Feeding Motion Program (ID1 trajectory + Forearm Scoop Dip + Elbow Inward Pull + Lift + MPU live leveling)
// 8/9 are reserved for manual and paused samples in saved comparison curves.
enum EatPhase : uint8_t { EAT_IDLE = 0, EAT_TO_BOWL, EAT_SCOOP_DIP, EAT_SCOOP_PULL, EAT_SCOOP_LIFT, EAT_TO_MOUTH, EAT_HOLD_MOUTH, EAT_RETURN_BOWL, EAT_TO_REST = 10 };
EatPhase gEatPhase       = EAT_IDLE;
uint32_t gEatPhaseStart  = 0;
int16_t  gRestPos[3]     = {1682, 2048, 2048}; // Elbow-on-table standby position
int16_t  gBowlPos[3]     = {2048, 2048, 2048};
int16_t  gMouthPos[3]    = {0,    2048, 2048};
bool     gHasTeach       = false;
char     gLastEatErr[64] = "";
uint32_t gDisarmHoldUntilMs = 0;
static constexpr float SCOOP_MAX_DEG = 25.0f; // Nominal setting, not measured spoon angle.
float    gScoopAngleDeg  = SCOOP_MAX_DEG;
float    gScoopOffsetNow = 0.0f;
int16_t  gLevelBasePos[3]  = {2048, 2048, 2048};
int16_t  gLastSentPos[3]   = {2048, 2048, 2048};
int16_t  gScoopBasePos1    = 2048;
uint32_t gLevelSoftUntilMs = 0;
uint8_t  gMpuSpoonFails    = 0;
uint8_t  gMpuForearmFails  = 0;  // Live ramped scoop offset added to forearm leveling target

bool setStopLock(bool locked) {
  Preferences p;
  if (!p.begin("feedstop", false)) return false;
  bool ok = p.putBool("locked", locked) == 1 && p.getBool("locked", !locked) == locked;
  p.end();
  return ok;
}

#include "compare125.h"
bool disarmAll(const char* reason) {
  bool testFault=active125>=0;
  if(testFault)stopLocked=true;
  // Snapshot only. Never override the initial fault with a verification or a later stop request.
  if(stopLocked && !fault153[0] && strcmp(reason,"verify before reset")){
    const char* names[]={"rest timeout","scoop timeout","waypoint timeout","elbow start changed","elbow range","lost feedback","comparison interrupted","manual test","web emergency stop","elbow torque-disable unverified","spoon MPU read lost","forearm MPU read lost","overload >0.5s","pause feedback lost","resume feedback lost","heartbeat timeout","trial time limit","trial sample limit","trial imu offline","elbow discontinuity"};
    int code=99;for(unsigned j=0;j<sizeof(names)/sizeof(names[0]);++j)if(!strcmp(reason,names[j])){code=j+1;break;}
    fault153[0]=code;fault153[1]=gEatPhase;fault153[2]=gPresentPos[0];fault153[3]=gTargetPos[0];fault153[4]=0;
    if(code==6)for(int j=0;j<3;++j)if(!gServoOnline[j]){fault153[4]=axes[j].id;break;}
  }
  bool allDisabled = true;
  // Send OFF to every axis before waiting for any individual response.
  for (int i=0;i<3;++i) stsSetTorqueEnable(axes[i].id, false);
  gEatWaiting = false;
  gArmed = false;
  gLevelArmed = false;
  gEatPhase = EAT_IDLE;
  gScoopOffsetNow = 0.0f;
  gElbowPulseActive = false;
  for (int i = 0; i < 3; ++i) {
    bool disabled = false;
    for (int attempt = 0; attempt < 4 && !disabled; ++attempt) {
      stsSetTorqueEnable(axes[i].id, false);
      delay(25);
      uint8_t torqueEnable = 0xFF;
      if (stsReadBytes(axes[i].id, REG_TORQUE_ENABLE, 1, &torqueEnable) &&
          torqueEnable == 0) {
        disabled = true;
      }
    }
    if (!disabled) {
      allDisabled = false;
      Serial.printf("[SAFETY] ERROR: ID%d torque-disable could not be verified; cut servo power.\n",
                    axes[i].id);
    }
    gOverloadStart[i] = 0;
  }
  if (Serial) Serial.printf("[SAFETY] DISARMED (%s)\n", reason);
  if(testFault){stopVerified=allDisabled;stopSaved=setStopLock(true);finish125(3);}
  return allDisabled;
}

bool disarmElbowOnly(const char* reason) {
  bool elbowDisabled = false;
  gArmed = false;
  gEatPhase = EAT_IDLE;
  gScoopOffsetNow = 0.0f;
  gElbowPulseActive = false;
  for (int attempt = 0; attempt < 4 && !elbowDisabled; ++attempt) {
    stsSetTorqueEnable(axes[0].id, false);
    delay(25);
    uint8_t torqueEnable = 0xFF;
    if (stsReadBytes(axes[0].id, REG_TORQUE_ENABLE, 1, &torqueEnable) &&
        torqueEnable == 0) {
      elbowDisabled = true;
    }
  }
  gOverloadStart[0] = 0;
  if (elbowDisabled) {
    gLevelArmed = true;
    if (Serial) Serial.printf("[LEVEL] Elbow disarmed (%s); ID2+ID3 standby leveling ON\n", reason);
  } else {
    disarmAll("elbow torque-disable unverified");
  }
  return elbowDisabled;
}

bool armLevelOnly() {
  if (stopLocked || gPaused || millis() < gDisarmHoldUntilMs) return false;
  if (!mpuSpoon.online || !mpuForearm.online || !mpuSpoon.initialized || !mpuForearm.initialized) return false;
  for (int i = 1; i < 3; ++i) {
    int16_t pos; uint16_t load; float v; uint8_t t;
    if (!stsReadFeedback(axes[i].id, pos, load, v, t)) {
      snprintf(gLastEatErr, sizeof(gLastEatErr), "舵机ID%d离线(请查电池/线)", axes[i].id);
      return false;
    }
    if (pos >= 0 && pos <= 4095) {
      if (pos < axes[i].minPos) axes[i].minPos = max((int16_t)0, (int16_t)(pos - 150));
      if (pos > axes[i].maxPos) axes[i].maxPos = min((int16_t)4095, (int16_t)(pos + 150));
    }
    gServoOnline[i]  = true;
    gPresentPos[i]   = pos;
    gTargetPos[i]    = pos;
    gLevelBasePos[i] = pos;
    gLastSentPos[i]  = pos;
  }
  stsSetTorqueEnable(axes[0].id, false);
  for (int i = 1; i < 3; ++i) {
    stsSetTorqueLimit(axes[i].id, (uint16_t)gTorquePct * 10u);
    stsMove(axes[i].id, gTargetPos[i], 150, 15);
    stsSetTorqueEnable(axes[i].id, true);
  }
  gRollInt = 0.0f;
  gPitchInt = 0.0f;
  gLevelSoftUntilMs = millis() + 800;
  gLevelArmed = true;
  if (Serial) Serial.println("[LEVEL] Standby leveling ON (bumpless current-pos anchor, soft-start 1.5s)");
  return true;
}

uint8_t gEatPhaseRaw() { return (uint8_t)gEatPhase; }
float gSpoonRoll()     { return mpuSpoon.rollFilt; }
float gSpoonPitch()    { return mpuSpoon.pitchFilt; }
float gForearmRoll()   { return mpuForearm.rollFilt; }
float gForearmPitch()  { return mpuForearm.pitchFilt; }

void applyTorquePctLive() {
  uint16_t lim = (uint16_t)gTorquePct * 10u;
  for (int i = 0; i < 3; ++i) stsSetTorqueLimit(axes[i].id, lim);
}

bool saveWebTuningParamsChecked() {
  if (!axisPrefs.begin(AXIS_PREFS_NAMESPACE, false)) return false;
  bool ok = true;
  ok = ok && (axisPrefs.putUShort("eatSpd", gEatSpeed) > 0);
  ok = ok && (axisPrefs.putUShort("lvlSpdV2", gLevelSpeed) > 0);
  ok = ok && (axisPrefs.putUChar("pullPct", gScoopPullPct) > 0);
  ok = ok && (axisPrefs.putFloat("scoop30", gScoopAngleDeg) > 0);
  ok = ok && (axisPrefs.putUChar("assistV2", gAssistPct) > 0);
  ok = ok && (axisPrefs.putUChar("torque", gTorquePct) > 0);
  ok = ok && (axisPrefs.putUChar("waitSec", gWaitSec) > 0);
  ok = ok && (axisPrefs.putInt("rest1", gRestPos[0]) > 0);
  ok = ok && (axisPrefs.putInt("bowl1", gBowlPos[0]) > 0);
  ok = ok && (axisPrefs.putInt("mouth1", gMouthPos[0]) > 0);
  ok = ok && (axisPrefs.putBool("webCfg", true) > 0);
  axisPrefs.end();
  return ok;
}

void saveWebTuningParams() {
  (void)saveWebTuningParamsChecked();
}

void loadWebTuningParams() {
  axisPrefs.begin(AXIS_PREFS_NAMESPACE, true);
  if (axisPrefs.isKey("rest1")) gRestPos[0] = (int16_t)axisPrefs.getInt("rest1", gRestPos[0]);
  if (axisPrefs.getBool("webCfg", false)) {
    gEatSpeed     = constrain(axisPrefs.getUShort("eatSpd", 560), 150, 800);
    // Versioned keys intentionally do not inherit the old, web-hidden low-speed values.
    gLevelSpeed   = constrain(axisPrefs.getUShort("lvlSpdV2", LEVEL_SPEED_DEFAULT), 800, 4000);
    gScoopPullPct = constrain(axisPrefs.getUChar("pullPct", 45), 10, 70);
    const float savedDip = axisPrefs.getFloat("scoop30", SCOOP_MAX_DEG);
    gScoopAngleDeg = isfinite(savedDip) ? constrain(savedDip, 10.0f, SCOOP_MAX_DEG) : SCOOP_MAX_DEG;
    gAssistPct    = constrain(axisPrefs.getUChar("assistV2", LEVEL_ASSIST_DEFAULT), 20, 150);
    gTorquePct    = constrain(axisPrefs.getUChar("torque", 85), 30, 95);
    gWaitSec      = constrain(axisPrefs.getUChar("waitSec", 5), 2, 15);
  } else {
    gEatSpeed   = 560;
    gLevelSpeed = LEVEL_SPEED_DEFAULT;
    gAssistPct  = LEVEL_ASSIST_DEFAULT;
    if (gHasTeach && abs(gMouthPos[0] - 490) <= 5) {
      gMouthPos[0] = 0;
    }
  }
  axisPrefs.end();
}

void resetWebTuningParams() {
  gEatSpeed = 560; gLevelSpeed = LEVEL_SPEED_DEFAULT; gScoopPullPct = 45;
  gScoopAngleDeg = SCOOP_MAX_DEG; gAssistPct = LEVEL_ASSIST_DEFAULT; gTorquePct = 85; gWaitSec = 5;
  applyTorquePctLive();
  saveWebTuningParams();
}

static bool reteachComplete153() {
  Preferences chk;
  if (!chk.begin("teachchk", true)) return true;
  const bool need = chk.getBool("need", false);
  const uint8_t mask = chk.getUChar("mask", 0);
  chk.end();
  return !need || mask == 0x07;
}

static void markReteachPoint153(uint8_t which) {
  Preferences chk;
  if (!chk.begin("teachchk", false)) return;
  const uint8_t mask = (uint8_t)(chk.getUChar("mask", 0) | (1u << which));
  (void)chk.putUChar("mask", mask);
  chk.end();
  if (Serial) Serial.printf("[TEACH] post-maintenance teach mask=%u/7\n", (unsigned)mask);
}

bool webTeachPoint(uint8_t which, int16_t* savedPosOut, const char** errOut) {
  if (gEatPhase!=EAT_IDLE) {
    if(errOut)*errOut="进食中不能更改示教位置";
    return false;
  }
  if (which > 2) {
    if (errOut) *errOut = "无效示教点";
    return false;
  }
  if (stopLocked && !stopVerified) {
    if (errOut) *errOut = "卸力未确认，禁止示教";
    return false;
  }
  if (!id1MultiReady153()) {
    if (errOut) *errOut = "ID1多圈配置未完成，请先执行维护";
    return false;
  }
  int16_t pos = 0; uint16_t load = 0; float v = 0; uint8_t t = 0;
  if (!stsReadFeedback(axes[0].id, pos, load, v, t) ||
      pos < ID1_MULTI_MIN || pos > ID1_MULTI_MAX) {
    if (errOut) *errOut = "舵机ID1离线或位置超出多圈范围，未覆盖旧值";
    return false;
  }
  // Snapshot RAM values for rollback if NVS write fails (never enables torque or moves any servo)
  const int16_t oldRest = gRestPos[0], oldBowl = gBowlPos[0], oldMouth = gMouthPos[0];
  const bool oldHasTeach = gHasTeach;
  const int16_t oldMin = axes[0].minPos, oldMax = axes[0].maxPos;
  if (which == 0)      { gRestPos[0]  = pos; }
  else if (which == 1) { gBowlPos[0]  = pos; }
  else                 { gMouthPos[0] = pos; gHasTeach = true; }
  int16_t lo = min(gRestPos[0], min(gBowlPos[0], gMouthPos[0])) - 250;
  int16_t hi = max(gRestPos[0], max(gBowlPos[0], gMouthPos[0])) + 250;
  if (lo < ID1_MULTI_MIN) lo = ID1_MULTI_MIN;
  if (hi > ID1_MULTI_MAX) hi = ID1_MULTI_MAX;
  if (lo < axes[0].minPos) axes[0].minPos = lo;
  if (hi > axes[0].maxPos) axes[0].maxPos = hi;
  if (!saveAxisCalibration() || !saveWebTuningParamsChecked()) {
    gRestPos[0] = oldRest; gBowlPos[0] = oldBowl; gMouthPos[0] = oldMouth;
    gHasTeach = oldHasTeach; axes[0].minPos = oldMin; axes[0].maxPos = oldMax;
    if (errOut) *errOut = "NVS保存失败，已回滚内存旧值";
    return false;
  }
  gPresentPos[0] = pos;
  markReteachPoint153(which);
  if (savedPosOut) *savedPosOut = pos;
  return true;
}

#include "elbow153.h"
static Route153 route153;
static Track154 track154;
bool brakeInPlace() {
  bool allHeld = true;
  for (int i = 0; i < 3; ++i) {
    int16_t pos; uint16_t load; float v; uint8_t t;
    if (stsReadFeedback(axes[i].id, pos, load, v, t)) {
      if(i==0 && gEatPhase!=EAT_IDLE){
        track154.count=0;
        if(!track154.push(pos,millis(),route153.speed)||!route153.inside(track154.pos))return false;
        pos=track154.pos;
      }
      gPresentPos[i] = pos;
      gTargetPos[i]  = pos;
      stsMove(axes[i].id, pos, 100, 10);
    } else {
      allHeld = false;
    }
  }
  return allHeld;
}

void armAll() {
  if (stopLocked) return;
  if (gPaused) {
    Serial.println("[WARN] System is paused.");
    return;
  }
  if (!mpuSpoon.online || !mpuForearm.online || !mpuSpoon.initialized || !mpuForearm.initialized) {
    snprintf(gLastEatErr, sizeof(gLastEatErr), "MPU传感器未就绪");
    return;
  }
  // Phase 1: read all 3 servos BEFORE enabling torque on any axis (abort cleanly if any axis fails)
  int16_t readPos[3] = {0, 0, 0};
  for (int i = 0; i < 3; ++i) {
    int16_t pos; uint16_t load; float v; uint8_t t;
    if (!stsReadFeedback(axes[i].id, pos, load, v, t)) {
      gServoOnline[i] = false;
      snprintf(gLastEatErr, sizeof(gLastEatErr), "舵机ID%d读数失败，取消使能", axes[i].id);
      return;
    }
    gServoOnline[i] = true;
    readPos[i] = pos;
  }
  // Phase 2: anchor to actual current positions, write goal BEFORE enabling torque
  for (int i = 0; i < 3; ++i) {
    gPresentPos[i] = readPos[i];
    gTargetPos[i]  = constrain(readPos[i], axes[i].minPos, axes[i].maxPos);
    if (i == 0) {
      stsSetTorqueLimit(axes[i].id, 550);
      stsSetTorqueEnable(axes[i].id, false);
    } else {
      gLevelBasePos[i] = gTargetPos[i];
      gLastSentPos[i]  = gTargetPos[i];
      stsSetTorqueLimit(axes[i].id, (uint16_t)gTorquePct * 10u);
      stsMove(axes[i].id, gTargetPos[i], 150, 15);
      stsSetTorqueEnable(axes[i].id, true);
    }
  }
  // Auto-zero forearm gzBias right on arm (40ms) so resting Yaw is guaranteed 0 deg/s
  if (mpuForearm.online) {
    float gzSum = 0.0f;
    int n = 0;
    for (int k = 0; k < 10; ++k) {
      float r, p, gz;
      if (mpuReadAccAnglesAndGz(mpuForearm, r, p, gz)) { gzSum += gz; n++; }
      delay(4);
    }
    if (n > 0) mpuForearm.gzBias = gzSum / n;
    mpuForearm.yawRate = 0.0f;
  }
  gElbowTarget = (float)gPresentPos[0];
  gElbowPulseActive = false;
  gElbowCooldownUntilMs = millis() + 250;
  gElbowLoadFilt = 0.0f;
  gRollInt = 0.0f;
  gPitchInt = 0.0f;
  gLevelSoftUntilMs = millis() + 800;
  gArmed = true;
  Serial.println("[STATE] ARMED (bumpless current-pos anchor, soft-start 1.2s)");
}


// Read-only display cache. No new bus requests while feeding. Never update motion state from this cache.
static bool readLimits153(uint8_t* b){
  if(!stsReadBytes(axes[0].id,9,4,b)){lo153=hi153=-1;return false;}
  lo153=b[0]+256*b[1];hi153=b[2]+256*b[3];limitsAt153=millis();return true;
}
static void displayPoll153(){
  static bool polled=false;static uint32_t last=0;uint32_t now=millis();
  if(gArmed || gEatPhase!=EAT_IDLE || (polled && now-last<120))return;
  polled=true;last=now;uint8_t b[4];
  if(!stsReadBytes(axes[0].id,REG_PRESENT_POS,2,b,3)){valid153=false;lo153=hi153=-1;return;}
  int raw=b[0]+256*b[1];rawElbow153=(raw&0x8000)?-(raw&0x7fff):raw;
  valid153=true;seen153=millis();
  if(!gLevelArmed && (lo153<0 || now-limitsAt153>=5000))readLimits153(b);
}
void startEat() {
  if (stopLocked) return;
  gLastEatErr[0] = '\0';
  if (gPaused || gEatPhase != EAT_IDLE) return;
  gEatWaiting = false;
  if (!gHasTeach || !mpuSpoon.online || !mpuForearm.online) {
    snprintf(gLastEatErr, sizeof(gLastEatErr), "%s", !gHasTeach ? "请先示教碗位和嘴位" : "MPU传感器离线");
    Serial.println("[EAT] Need saved bowl/mouth points and both MPUs.");
    return;
  }
  for (int i = 0; i < 3; ++i) {
    int16_t pos;
    uint16_t load;
    float volt;
    uint8_t temp;
    if (!stsReadFeedback(axes[i].id, pos, load, volt, temp)) {
      snprintf(gLastEatErr, sizeof(gLastEatErr), "舵机ID%d离线(请查电池)", axes[i].id);
      if (Serial) Serial.printf("[EAT] Servo ID%d offline.\n", axes[i].id);
      return;
    }
    // Auto-expand soft limits within each axis' supported position range.
    const int16_t axisHi = (i == 0) ? ID1_MULTI_MAX : 4095;
    if (pos >= 0 && pos <= axisHi) {
      if (pos < axes[i].minPos) axes[i].minPos = max((int16_t)0, (int16_t)(pos - 150));
      if (pos > axes[i].maxPos) axes[i].maxPos = min(axisHi, (int16_t)(pos + 150));
    }
  }
  // Refuse to move unless ID1 has the verified multi-turn configuration.
  if (!reteachComplete153()) {
    snprintf(gLastEatErr,sizeof(gLastEatErr),"维护后请重新示教手肘、碗、嘴三个位置");
    return;
  }
  if (!id1MultiReady153()) {
    snprintf(gLastEatErr,sizeof(gLastEatErr),"ID1多圈配置未完成，请先执行维护");
    return;
  }
  int16_t actual153; uint16_t load153; float volts153; uint8_t temp153;
  if(!stsReadFeedback(axes[0].id,actual153,load153,volts153,temp153) ||
     !route153.plan(actual153,gRestPos[0],gBowlPos[0],gMouthPos[0],gScoopPullPct,gEatSpeed)){
    snprintf(gLastEatErr,sizeof(gLastEatErr),"肘部位置或三点示教超出多圈范围，已取消");
    return;
  }
  armAll();
  if (!gArmed) return;
  if (!gServoOnline[0] || !gServoOnline[1] || !gServoOnline[2] || gPaused) {
    disarmAll("feeding preflight interrupted");
    return;
  }
  if(!route153.inside(gPresentPos[0]) || abs(gPresentPos[0]-route153.start)>80){
    lock125("elbow start changed");return;
  }
  route153.start=gPresentPos[0];
  track154.reset(route153.start,seen153);
  stsSetTorqueLimit(axes[0].id, (uint16_t)gTorquePct * 10u);
  stsMove(axes[0].id, route153.start,route153.speed,30);
  stsSetTorqueEnable(axes[0].id, true);
  gTargetPos[0]=route153.rest;
  stsMove(axes[0].id,route153.rest,route153.speed,30);
  gEatPhase = EAT_TO_REST;
  gEatPhaseStart = millis();
  if (Serial) Serial.printf("[EAT] ID1-fix155 Start(%d)->Rest(%d)->Bowl(%d)->Mouth(%d)->Rest(%d) @ %u steps/s\n",
                route153.start, route153.rest, route153.bowl, route153.mouth, route153.rest, (unsigned)route153.speed);
}

void triggerEatOnce() {
  if (stopLocked) return;
  if (gEatPhase != EAT_IDLE) {
    if (gPaused) togglePauseAction();
    return;
  }
  gPaused = false;
  startEat();
}

void togglePauseAction() {
  if (stopLocked) return;
  const uint32_t nowMs = millis();
  if (!gPaused) {
    gPaused = true;
    gPauseStartedMs = nowMs;
    if ((gArmed || gLevelArmed) && !brakeInPlace()) disarmAll("pause feedback lost");
    if (Serial.availableForWrite() >= 45) Serial.println("[PAUSE] Holding position");
  } else {
    if ((gArmed || gLevelArmed) && !brakeInPlace()) disarmAll("resume feedback lost");
    const uint32_t pauseTime = millis() - gPauseStartedMs;
    if (gEatPhase != EAT_IDLE) gEatPhaseStart += pauseTime;
    gPaused = false;
    if (Serial.availableForWrite() >= 45) Serial.println("[PAUSE] Resuming");
  }
}

void pollPauseButton(uint32_t nowMs) {
  // Edge-toggle for latching (LB10B) or momentary switch: every state flip = 1 click!
  // Idle -> Eat once; Eating -> Pause; Paused -> Resume.
  const bool raw = digitalRead(PIN_PAUSE_BTN);
  if (raw != gLastBtnRaw) {
    gLastBtnRaw = raw;
    gBtnChangeMs = nowMs;
  }
  if (raw != gBtnStable && (nowMs - gBtnChangeMs >= 60)) {
    gBtnStable = raw;
    if (gEatPhase == EAT_IDLE) {
      triggerEatOnce();
    } else {
      togglePauseAction();
    }
  }
}

bool mpuReadAccAnglesAndGz(ImuState& imu, float& outRoll, float& outPitch, float& outGz) {
  if (!imu.online) return false;
  Wire.beginTransmission(imu.addr);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)imu.addr, 14) != 14) return false;
  int16_t ax = (Wire.read() << 8) | Wire.read();
  int16_t ay = (Wire.read() << 8) | Wire.read();
  int16_t az = (Wire.read() << 8) | Wire.read();
  (void)((Wire.read() << 8) | Wire.read()); // temp
  (void)((Wire.read() << 8) | Wire.read()); // gx
  (void)((Wire.read() << 8) | Wire.read()); // gy
  int16_t gz = (Wire.read() << 8) | Wire.read();
  float fax = ax / 8192.0f;
  float fay = ay / 8192.0f;
  float faz = az / 8192.0f;
  outRoll  = atan2f(fay, faz) * 57.29578f;
  outPitch = atan2f(-fax, sqrtf(fay * fay + faz * faz)) * 57.29578f;
  outGz    = gz / 65.5f;
  return true;
}

void mpuZeroFromAccel(ImuState& imu) {
  if (!imu.online) mpuInit(imu);
  if (!imu.online) return;
  float sr = 0, cr = 0, sp = 0, cp = 0, gzSum = 0;
  int n = 0;
  for (int i = 0; i < 20; ++i) {
    float r, p, gz;
    if (mpuReadAccAnglesAndGz(imu, r, p, gz)) {
      float rr = r * 0.01745329f;
      float pr = p * 0.01745329f;
      sr += sinf(rr); cr += cosf(rr);
      sp += sinf(pr); cp += cosf(pr);
      gzSum += gz;
      n++;
    }
    delay(4);
  }
  if (n > 0) {
    float avgR = atan2f(sr, cr) * 57.29578f;
    float avgP = atan2f(sp, cp) * 57.29578f;
    imu.roll = avgR;
    imu.pitch = avgP;
    imu.rollZero = avgR;
    imu.pitchZero = avgP;
    imu.gzBias = gzSum / n;
    imu.rollFilt = 0.0f;
    imu.pitchFilt = 0.0f;
    imu.yawRate = 0.0f;
    imu.initialized = true;
  }
}

void calibrateZero() {
  mpuZeroFromAccel(mpuSpoon);
  mpuZeroFromAccel(mpuForearm);
  gRollInt = 0.0f;
  gPitchInt = 0.0f;
  axisPrefs.begin(AXIS_PREFS_NAMESPACE, false);
  axisPrefs.putFloat("sr0", mpuSpoon.rollZero);
  axisPrefs.putFloat("sp0", mpuSpoon.pitchZero);
  axisPrefs.putFloat("fr0", mpuForearm.rollZero);
  axisPrefs.putFloat("fp0", mpuForearm.pitchZero);
  axisPrefs.putFloat("fgzb", mpuForearm.gzBias);
  axisPrefs.putBool("imuCal", true);
  axisPrefs.end();
  Serial.printf("[CAL] Pure-gravity zero + gzBias(%.2f) locked & saved to NVS (Spoon=%.1f/%.1f, Forearm=%.1f/%.1f).\n",
                mpuForearm.gzBias, mpuSpoon.rollZero, mpuSpoon.pitchZero, mpuForearm.rollZero, mpuForearm.pitchZero);
}

void loadImuZero() {
  axisPrefs.begin(AXIS_PREFS_NAMESPACE, true);
  if (axisPrefs.getBool("imuCal", false)) {
    mpuSpoon.rollZero    = axisPrefs.getFloat("sr0", 0.0f);
    mpuSpoon.pitchZero   = axisPrefs.getFloat("sp0", 0.0f);
    mpuForearm.rollZero  = axisPrefs.getFloat("fr0", 0.0f);
    mpuForearm.pitchZero = axisPrefs.getFloat("fp0", 0.0f);
    mpuForearm.gzBias    = axisPrefs.getFloat("fgzb", 0.0f);
    Serial.println("[CAL] Loaded saved MPU horizontal zero + gzBias from NVS.");
  }
  if (axisPrefs.getBool("teachOk", false)) {
    gBowlPos[0]  = (int16_t)axisPrefs.getInt("bowl1", 2048);
    gBowlPos[1]  = (int16_t)axisPrefs.getInt("bowl2", 2048);
    gBowlPos[2]  = (int16_t)axisPrefs.getInt("bowl3", 2048);
    gMouthPos[0] = (int16_t)axisPrefs.getInt("mouth1", 837);
    gMouthPos[1] = (int16_t)axisPrefs.getInt("mouth2", 2048);
    gMouthPos[2] = (int16_t)axisPrefs.getInt("mouth3", 2048);
    gHasTeach = true;
    Serial.printf("[TEACH] Loaded 3-axis waypoints: bowl=[%d,%d,%d], mouth=[%d,%d,%d]\n",
                  gBowlPos[0], gBowlPos[1], gBowlPos[2], gMouthPos[0], gMouthPos[1], gMouthPos[2]);
  }
  axisPrefs.end();
}

void reportPositions() {
  for (int i = 0; i < 3; ++i) {
    int16_t pos = 0; uint16_t load = 0; float v = 0; uint8_t t = 0;
    if (stsReadFeedback(axes[i].id, pos, load, v, t)) {
      Serial.printf("[POS] ID%d (%s): current=%d limits=[%d,%d] neutral=%d load=%u %.1fV %uC\n",
                    axes[i].id, axes[i].name, pos, axes[i].minPos, axes[i].maxPos,
                    axes[i].neutralPos, load, v, t);
    } else {
      Serial.printf("[POS] ID%d (%s): NOT RESPONDING\n", axes[i].id, axes[i].name);
    }
  }
}

void centerAtCurrent() {
  bool allSaved = true;
  for (int i = 0; i < 3; ++i) {
    int16_t pos = 0; uint16_t load = 0; float v = 0; uint8_t t = 0;
    if (stsReadFeedback(axes[i].id, pos, load, v, t)) {
      if (pos < axes[i].minPos || pos > axes[i].maxPos) {
        Serial.printf("[CENTER] ID%d (%s) REJECTED: current=%d is outside limits=[%d,%d]\n",
                      axes[i].id, axes[i].name, pos, axes[i].minPos, axes[i].maxPos);
        allSaved = false;
        continue;
      }
      axes[i].neutralPos = pos;
      gPresentPos[i] = pos;
      gTargetPos[i] = pos;
      Serial.printf("[CENTER] ID%d (%s) neutral=%d\n", axes[i].id, axes[i].name, pos);
    } else {
      Serial.printf("[CENTER] ID%d (%s) FAILED\n", axes[i].id, axes[i].name);
      allSaved = false;
    }
  }
  if (allSaved) {
    saveAxisCalibration();
    Serial.println("[CAL] Neutral points saved to NVS.");
  }
}

void scanDevices() {
  Serial.println("=== I2C Scan (GPIO8=SDA, GPIO9=SCL) ===");
  for (uint8_t a = 1; a < 127; ++a) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) {
      Serial.printf("  Found I2C 0x%02X %s\n", a,
        a == 0x68 ? "(MPU-A Spoon)" : (a == 0x69 ? "(MPU-B Forearm)" : ""));
    }
  }
  Serial.println("=== Servo Bus Scan (GPIO20=RX, GPIO21=TX @ 1Mbps) ===");
  int found = 0;
  for (uint8_t id = 1; id <= 10; ++id) {
    if (stsPing(id)) {
      int16_t pos = 0; uint16_t load = 0; float v = 0; uint8_t t = 0;
      stsReadFeedback(id, pos, load, v, t);
      Serial.printf("  Found Servo ID=%u | pos=%d | load=%u | %.1fV | %uC\n", id, pos, load, v, t);
      found++;
    }
  }
  if (found == 0) Serial.println("  No servos responded (normal if 2S battery not connected yet).");
}

void printHelp() {
  Serial.println(F(
    "\n--- AdaptiveEat V2.2 CLI Commands ---\n"
    "  scan                : Scan I2C (0x68/0x69) & Servo IDs (1..10)\n"
    "  setid <old> <new>   : Change single servo ID (connect 1 servo at a time)\n"
    "  cal                 : Zero both MPU6050s at current level posture\n"
    "  pos                 : Read servo positions, limits and neutral points\n"
    "  center              : Set servo neutral points from current positions (no motion)\n"
    "  mid <id>            : Reset STS3215 internal midpoint to 2048 at current posture\n"
    "  raw <id> <addr> <n> : Read n raw bytes from a servo control-table address\n"
    "  arm / disarm        : Enable / disable assistive servo torque\n"
    "  lim <id> <min> <max>: Set soft limits for ID 1..3\n"
    "  sign <id> <1|-1>    : Flip compensation direction for ID 1..3 live\n"
    "  torque <id> <pct>   : Set manual-test torque limit (0..100)\n"
    "  move <id> <pos>     : Manual slow test move within configured limits\n"
    "  log on / log off    : Toggle CSV telemetry for contract OFF-vs-ON comparison\n"
    "  status on / off     : Toggle human-readable 2Hz status stream\n"
    "  help                : Show this menu\n"
  ));
}

void handleCli(String line) {
  if (stopLocked) return;
  line.trim();
  if((active125>=0 || gEatPhase!=EAT_IDLE) && line!="disarm")return;
  if (line.length() == 0) return;

  if (line == "help") { printHelp(); }
  else if (line == "scan") { scanDevices(); }
  else if (line == "cal") { calibrateZero(); }
  else if (line == "pos") { reportPositions(); }
  else if (line == "center") { centerAtCurrent(); }
  else if (line == "teach bowl") {
    bool ok = id1MultiReady153();
    for (int i = 0; i < 3; ++i) {
      int16_t pos = 0; uint16_t load = 0; float v = 0; uint8_t t = 0;
      if (stsReadFeedback(axes[i].id, pos, load, v, t)) {
        if (i == 0) {
          if (pos < ID1_MULTI_MIN || pos > ID1_MULTI_MAX) ok = false;
          else gBowlPos[0] = pos;
        } else {
          gBowlPos[i] = constrain(pos, axes[i].minPos, axes[i].maxPos);
        }
      } else { ok = false; }
    }
    if (ok) {
      axisPrefs.begin(AXIS_PREFS_NAMESPACE, false);
      axisPrefs.putInt("bowl1", gBowlPos[0]);
      axisPrefs.putInt("bowl2", gBowlPos[1]);
      axisPrefs.putInt("bowl3", gBowlPos[2]);
      axisPrefs.end();
      markReteachPoint153(1);
      Serial.printf("[TEACH] 3-axis BOWL = [%d, %d, %d] saved to NVS.\n", gBowlPos[0], gBowlPos[1], gBowlPos[2]);
    } else {
      Serial.println("[TEACH] Failed: ID1 not multi-turn-ready or servo read failed.");
    }
  }
  else if (line == "teach mouth") {
    bool ok = id1MultiReady153();
    for (int i = 0; i < 3; ++i) {
      int16_t pos = 0; uint16_t load = 0; float v = 0; uint8_t t = 0;
      if (stsReadFeedback(axes[i].id, pos, load, v, t)) {
        if (i == 0) {
          if (pos < ID1_MULTI_MIN || pos > ID1_MULTI_MAX) ok = false;
          else gMouthPos[0] = pos;
        } else {
          gMouthPos[i] = constrain(pos, axes[i].minPos, axes[i].maxPos);
        }
      } else { ok = false; }
    }
    if (ok) {
      gHasTeach = true;
      axisPrefs.begin(AXIS_PREFS_NAMESPACE, false);
      axisPrefs.putInt("mouth1", gMouthPos[0]);
      axisPrefs.putInt("mouth2", gMouthPos[1]);
      axisPrefs.putInt("mouth3", gMouthPos[2]);
      axisPrefs.putBool("teachOk", true);
      axisPrefs.end();
      markReteachPoint153(2);
      Serial.printf("[TEACH] 3-axis MOUTH = [%d, %d, %d] saved to NVS (from BOWL [%d, %d, %d]).\n",
                    gMouthPos[0], gMouthPos[1], gMouthPos[2], gBowlPos[0], gBowlPos[1], gBowlPos[2]);
    } else {
      Serial.println("[TEACH] Failed: ID1 not multi-turn-ready or servo read failed.");
    }
  }
  else if (line.startsWith("scoop ")) {
    float deg = SCOOP_MAX_DEG;
    if (sscanf(line.c_str() + 6, "%f", &deg) == 1) {
      if (!isfinite(deg)) return;
      gScoopAngleDeg = constrain(deg, -SCOOP_MAX_DEG, SCOOP_MAX_DEG);
      Serial.printf("[SCOOP] Forearm scoop angle set to %.1f deg\n", gScoopAngleDeg);
    }
  }
  else if (line == "eat") { startEat(); }
  else if (line.startsWith("mid ")) {
    int id = 0;
    if (sscanf(line.c_str() + 4, "%d", &id) == 1 && id >= 1 && id <= 3) {
      uint8_t midCmd = 128; // STS3215 set current position as 2048 midpoint
      stsWriteBytes((uint8_t)id, REG_TORQUE_ENABLE, &midCmd, 1);
      delay(50);
      int16_t pos = 0; uint16_t load = 0; float v = 0; uint8_t t = 0;
      if (stsReadFeedback((uint8_t)id, pos, load, v, t)) {
        Serial.printf("[MID] ID%d reset to midpoint -> current=%d\n", id, pos);
      } else {
        Serial.printf("[MID] ID%d readback failed\n", id);
      }
    }
  }
  else if (line.startsWith("raw ")) {
    int id = 0, addr = 0, count = 0;
    if (sscanf(line.c_str() + 4, "%d %d %d", &id, &addr, &count) == 3 &&
        id >= 1 && id <= 3 && addr >= 0 && count >= 1 && count <= 16 &&
        addr + count <= 64) {
      uint8_t values[16] = {0};
      if (stsReadBytes((uint8_t)id, (uint8_t)addr, (uint8_t)count, values)) {
        Serial.printf("[RAW] ID%d addr=%d:", id, addr);
        for (int i = 0; i < count; ++i) Serial.printf(" %02X", values[i]);
        Serial.println();
      } else {
        Serial.printf("[RAW] ID%d addr=%d READ FAILED\n", id, addr);
      }
    } else {
      Serial.println("[RAW] usage: raw <id 1-3> <addr 0-63> <count 1-16>");
    }
  }
  else if (line == "arm") { armAll(); }
  else if (line == "disarm") { gDisarmHoldUntilMs = millis() + 15000UL; disarmAll("user CLI"); }
  else if (line == "log on") {
    gCsvLog = true; gStreamStatus = false;
    Serial.println("ms,mode,paused,spoon_roll,spoon_pitch,forearm_roll,forearm_pitch,pos1,pos2,pos3,load1,load2,load3");
  }
  else if (line == "log off") { gCsvLog = false; Serial.println("[LOG] CSV stopped."); }
  else if (line == "status on") { gStreamStatus = true; gCsvLog = false; }
  else if (line == "status off") { gStreamStatus = false; }
  else if (line.startsWith("setid ")) {
    int oldId = 0, newId = 0;
    if (sscanf(line.c_str() + 6, "%d %d", &oldId, &newId) == 2 && newId >= 1 && newId <= 253) {
      bool ok = stsChangeId((uint8_t)oldId, (uint8_t)newId);
      Serial.printf("[SETID] %d -> %d : %s\n", oldId, newId, ok ? "OK" : "FAILED");
    }
  }
  else if (line.startsWith("lim ")) {
    int id = 0, mn = 0, mx = 0;
    if (sscanf(line.c_str() + 4, "%d %d %d", &id, &mn, &mx) == 3 && id >= 1 && id <= 3 && mn < mx) {
      axes[id - 1].minPos = constrain(mn, -32767, 32767);
      axes[id - 1].maxPos = constrain(mx, -32767, 32767);
      saveAxisCalibration();
      Serial.printf("[LIM] ID%d (%s) = [%d, %d]\n", id, axes[id - 1].name, axes[id - 1].minPos, axes[id - 1].maxPos);
    }
  }
  else if (line == "boost") {
    // Unlock EEPROM: set Max Torque (addr 16) = 950 (95%) on ID1..3, and Multi-turn (addr 9..12 = 0) on ID2
    uint8_t unlock = 0, lock = 1;
    uint8_t maxT[2] = {0xB6, 0x03}; // 950
    uint8_t multiTurn[4] = {0, 0, 0, 0};
    for (int i = 0; i < 3; ++i) {
      uint8_t id = axes[i].id;
      stsWriteBytes(id, REG_LOCK, &unlock, 1); delay(15);
      stsWriteBytes(id, 16, maxT, 2); delay(15);
      if (id == 1 || id == 2) { stsWriteBytes(id, 9, multiTurn, 4); delay(15); }
      stsWriteBytes(id, REG_LOCK, &lock, 1); delay(15);
      stsSetTorqueLimit(id, DEFAULT_TORQUE_LIMIT);
    }
    Serial.println("[BOOST] EEPROM MaxTorque=950 (ID1..3) + MultiTurn enabled (ID2).");
  }
  else if (line.startsWith("sign ")) {
    int id = 0, s = 1;
    if (sscanf(line.c_str() + 5, "%d %d", &id, &s) == 2 && id >= 1 && id <= 3 && (s == 1 || s == -1)) {
      axes[id - 1].sign = (float)s;
      Serial.printf("[SIGN] ID%d (%s) sign=%+d\n", id, axes[id - 1].name, s);
    }
  }
  else if (line.startsWith("torque ")) {
    int id = 0, pct = 0;
    if (sscanf(line.c_str() + 7, "%d %d", &id, &pct) == 2 && id >= 1 && id <= 3) {
      pct = constrain(pct, 0, 100);
      gManualTorqueLimit[id - 1] = (uint16_t)(pct * 10);
      Serial.printf("[TORQUE] ID%d = %d%%\n", id, pct);
    }
  }
  else if (line.startsWith("move ")) {
    int id = 0, pos = 0;
    if (sscanf(line.c_str() + 5, "%d %d", &id, &pos) == 2 && id >= 1 && id <= 3) {
      int16_t clamped = constrain(pos, axes[id - 1].minPos, axes[id - 1].maxPos);
      stsSetTorqueLimit((uint8_t)id, gManualTorqueLimit[id - 1]);
      stsSetTorqueEnable((uint8_t)id, true);
      stsMove((uint8_t)id, clamped, 180, 20);
      Serial.printf("[MOVE] ID%d -> %d (clamped from %d)\n", id, clamped, pos);
    }
  }
  else {
    Serial.printf("[ERR] Unknown cmd: %s (type 'help')\n", line.c_str());
  }
}

// -------------------- Setup & Main Loop --------------------
uint32_t gLastImuUs   = 0;
uint32_t gLastCtrlMs  = 0;
uint32_t gLastPrintMs = 0;
String   gCliBuf;

void setup() {
  revision125=esp_random()|1u;
  const uint32_t bootMs = millis();
  Serial.begin(115200);
  delay(800);
  Serial.println("\n=== AdaptiveEat V2.2 (ESP32-C3 SuperMini) Booting ===");

  pinMode(PIN_PAUSE_BTN, INPUT_PULLUP);
  gBtnStable  = digitalRead(PIN_PAUSE_BTN);
  gLastBtnRaw = gBtnStable;
  gPaused     = false;
  gPauseStartedMs = bootMs;

  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
  Wire.setClock(400000);
  bool okA = mpuInit(mpuSpoon);
  bool okB = mpuInit(mpuForearm);
  Serial.printf("MPU-A (0x68 Spoon):   %s\n", okA ? "OK" : "NOT FOUND");
  Serial.printf("MPU-B (0x69 Forearm): %s\n", okB ? "OK" : "NOT FOUND");

  ServoBus.begin(SERVO_BAUD, SERIAL_8N1, PIN_SERVO_RX, PIN_SERVO_TX);
  bool bootOff = disarmAll("safe boot");
  Preferences stopStore;
  stopLocked = true;
  if (stopStore.begin("feedstop", false)) {
    stopSaved = stopStore.isKey("locked");
    stopLocked = stopSaved && stopStore.getBool("locked", true);
    stopStore.end();
  }
  stopVerified = stopLocked && bootOff;
  loadAxisCalibration();
  // Ensure Wrist ID3 has full wide range [400, 3750] around 2048 for large wrist tilts
  if (axes[2].minPos > 400)  axes[2].minPos = 400;
  if (axes[2].maxPos < 3750) axes[2].maxPos = 3750;
  loadImuZero();
  loadWebTuningParams();
  if (gHasTeach) {
    int16_t lo = min(gBowlPos[0], gMouthPos[0]) - 100;
    int16_t hi = max(gBowlPos[0], gMouthPos[0]) + 100;
    if (lo < ID1_MULTI_MIN) lo = ID1_MULTI_MIN;
    if (hi > ID1_MULTI_MAX) hi = ID1_MULTI_MAX;
    if (axes[0].minPos > lo) axes[0].minPos = lo;
    if (axes[0].maxPos < hi) axes[0].maxPos = hi;
    Serial.printf("[CAL] Elbow soft limits fitted to teach waypoints: [%d, %d]\n",
                  axes[0].minPos, axes[0].maxPos);
  }
  scanDevices();
  printHelp();

  gLastImuUs = micros();
  gEatWaiting = gHasTeach;
  gEatWaitStart = bootMs;
  init128();
  wifiPortalInit();
}

void loop() {
  wifiPortalPoll();
  pollPauseButton(millis());
  // 1. Handle Serial CLI
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (gCliBuf.length() > 0) {
        handleCli(gCliBuf);
        gCliBuf = "";
      }
    } else if (gCliBuf.length() < 96) {
      gCliBuf += c;
    }
  }

  const uint32_t nowMs = millis();

  // 3. Dual MPU6050 update @ ~100 Hz (auto-reinit if an MPU missed boot ACK)
  uint32_t nowUs = micros();
  if (nowUs - gLastImuUs >= 10000) {
    float dt = (nowUs - gLastImuUs) * 1e-6f;
    gLastImuUs = nowUs;
    static uint32_t lastRetryMs = 0;
    if ((!mpuSpoon.online || !mpuForearm.online) && (nowMs - lastRetryMs >= 500)) {
      lastRetryMs = nowMs;
      if (!mpuSpoon.online) mpuInit(mpuSpoon);
      if (!mpuForearm.online) mpuInit(mpuForearm);
    }
    if (mpuUpdate(mpuSpoon, dt)) {
      gMpuSpoonFails = 0;
    } else if (mpuSpoon.online && ++gMpuSpoonFails >= 5) {
      mpuSpoon.online = false;
      mpuSpoon.initialized = false;
      if (gArmed || gLevelArmed) disarmAll("spoon MPU read lost");
    }
    if (mpuUpdate(mpuForearm, dt)) {
      gMpuForearmFails = 0;
    } else if (mpuForearm.online && ++gMpuForearmFails >= 5) {
      mpuForearm.online = false;
      mpuForearm.initialized = false;
      if (gArmed || gLevelArmed) disarmAll("forearm MPU read lost");
    }
  }

  tick125();
  // Keep ID2+ID3 standby leveling active while waiting for button click (no auto-eat timer!)
  if (!stopLocked && !gPaused && !gArmed && !gLevelArmed && (nowMs - gLastLevelRetryMs >= 600)) {
    gLastLevelRetryMs = nowMs;
    armLevelOnly();
  }

  // 4. Assistive Control & Trend-Intent Feeding Assist @ 100 Hz (10ms, real-dt compensated in V2.5.1)
  if (nowMs - gLastCtrlMs >= 10) {
    const uint32_t ctrlDtMs = nowMs - gLastCtrlMs;
    gLastCtrlMs = nowMs;
    const float ctrlDt    = constrain((float)ctrlDtMs * 0.001f, 0.010f, 0.040f);
    const float dtScale   = constrain(ctrlDt / 0.010f, 1.0f, 2.5f);
    static uint32_t gDiagMaxDtMs = 10;
    static int16_t  gDiagPrevTgt[3] = {2048, 2048, 2048};
    static float    gDiagPeakTgtRate[3] = {0.0f, 0.0f, 0.0f};
    static int16_t  gDiagPrevFbPos[3] = {2048, 2048, 2048};
    static uint32_t gDiagPrevFbMs[3]  = {0, 0, 0};
    static float    gDiagPeakFbSpd[3] = {0.0f, 0.0f, 0.0f};
    static float    gDiagPeakErr[3]   = {0.0f, 0.0f, 0.0f};
    if (ctrlDtMs > gDiagMaxDtMs) gDiagMaxDtMs = ctrlDtMs;

    // Deadband helper: ignore tiny tremor (<5 deg/s), amplify intentional motion trend!
    auto trendBoost = [](float rate, float deadband, float k, float maxBoost) -> float {
      if (fabsf(rate) <= deadband) return 0.0f;
      float eff = (rate > 0.0f) ? (rate - deadband) : (rate + deadband);
      return constrain(eff * k, -maxBoost, maxBoost);
    };

    // Strong dual-axis anti-jitter filtering: zero gyro rate-boost so neither ID2 nor ID3 chatters
    if(gEatPhase!=EAT_IDLE && !track154.fresh(millis())){lock125("elbow discontinuity");return;}
    const bool scoopingOpenLoop = (gArmed && (gEatPhase == EAT_SCOOP_DIP || gEatPhase == EAT_SCOOP_PULL));
    gForeRollLPF   += 0.45f * (mpuForearm.rollFilt - gForeRollLPF);
    gSpoonRollLPF  += 0.45f * (mpuSpoon.rollFilt   - gSpoonRollLPF);
    gWristPitchLPF += 0.45f * (mpuSpoon.pitchFilt  - gWristPitchLPF);
    static constexpr float WRIST_PITCH_FILTER_HZ = 4.5f;
    static constexpr float WRIST_PITCH_GAIN_SCALE = 0.95f;
    const float wristOmega = 2.0f * PI * WRIST_PITCH_FILTER_HZ;
    float wristFilterRemaining = ctrlDt;
    while (wristFilterRemaining > 0.0001f) {
      const float h = (wristFilterRemaining > 0.010f) ? 0.010f : wristFilterRemaining;
      const float wristAccel = wristOmega * wristOmega * (gWristPitchLPF - gWristPitchSmooth)
                             - 2.0f * wristOmega * gWristPitchSmoothRate;
      gWristPitchSmoothRate += wristAccel * h;
      gWristPitchSmooth     += gWristPitchSmoothRate * h;
      wristFilterRemaining -= h;
    }
    const float wristPitchCtrl = gWristPitchSmooth;

    static float gPrevSpoonRollCtrl = 0.0f, gPrevWristPitchCtrl = 0.0f;
    const float rollDotCtrl  = (gSpoonRollLPF  - gPrevSpoonRollCtrl)  / ctrlDt;
    const float pitchDotCtrl = (wristPitchCtrl - gPrevWristPitchCtrl) / ctrlDt;
    gPrevSpoonRollCtrl  = gSpoonRollLPF;
    gPrevWristPitchCtrl = wristPitchCtrl;

    auto softDeadband = [](float v, float db) -> float {
      if (v > db)  return v - db;
      if (v < -db) return v + db;
      return 0.0f;
    };

    const bool standbyLevel = (gLevelArmed && !gArmed);
    if (standbyLevel && !gPaused) {
      // V2.5.1 Standby-Only: continuous soft-deadband (zero step discontinuity at +-1.5 deg, kills 60ms limit cycle!)
      // + real-dt compensation + degree-normalized smooth lag-taper for BOTH ID2 & ID3.
      const bool softWinStby = (nowMs < gLevelSoftUntilMs) && ((gLevelSoftUntilMs - nowMs) > 600UL); // 200ms soft-start
      const float softRoll  = softDeadband(gSpoonRollLPF,  1.5f);
      const float softPitch = softDeadband(wristPitchCtrl, 1.5f);
      const int16_t id2ErrSteps = (int16_t)(gTargetPos[1] - gPresentPos[1]);
      const int16_t id2LagAbs   = abs(id2ErrSteps);
      const bool id2SameDirLag  = ((float)id2ErrSteps * axes[1].sign * softRoll > 0.0f);
      float id2LagScale = 1.0f;
      if (id2SameDirLag && id2LagAbs > 80) {
        id2LagScale = (id2LagAbs >= 200) ? 0.0f : (float)(200 - id2LagAbs) / 120.0f;
      }
      const int16_t id3ErrSteps = (int16_t)(gTargetPos[2] - gPresentPos[2]);
      const int16_t id3LagAbs   = abs(id3ErrSteps);
      const bool id3SameDirLag  = ((float)id3ErrSteps * axes[2].sign * softPitch > 0.0f);
      float id3LagScale = 1.0f;
      if (id3SameDirLag && id3LagAbs > 32) {
        id3LagScale = (id3LagAbs >= 80) ? 0.0f : (float)(80 - id3LagAbs) / 48.0f;
      }
      const float kR = (softWinStby ? 0.055f : 0.088f) * id2LagScale * dtScale;
      const float kP = (softWinStby ? 0.050f : 0.072f) * WRIST_PITCH_GAIN_SCALE * id3LagScale * dtScale;
      if (kR > 0.0f && softRoll != 0.0f) {
        gRollInt = constrain(gRollInt + softRoll * kR, -110.0f, 110.0f);
      }
      if (kP > 0.0f && softPitch != 0.0f) {
        gPitchInt = constrain(gPitchInt + softPitch * kP, -110.0f, 110.0f);
      }
    } else if ((gArmed || gLevelArmed) && !gPaused && !scoopingOpenLoop) {
      // Eating phase (gArmed): 100% preserved V2.3.1 algorithm!
      const bool softWinNow = (nowMs < gLevelSoftUntilMs);
      const bool softWinId2 = (nowMs < gLevelSoftUntilMs) && ((gLevelSoftUntilMs - nowMs) > 450UL);
      const int16_t id2ErrSteps = (int16_t)(gTargetPos[1] - gPresentPos[1]);
      const int16_t id2LagAbs   = abs(id2ErrSteps);
      const bool id2SameDirLag  = ((float)id2ErrSteps * axes[1].sign * gSpoonRollLPF > 0.0f);
      float id2LagScale = 1.0f;
      if (id2SameDirLag && id2LagAbs > 80) {
        id2LagScale = (id2LagAbs >= 200) ? 0.0f : (float)(200 - id2LagAbs) / 120.0f;
      }
      const bool id3Lagging = (abs(gTargetPos[2] - gPresentPos[2]) > 35);
      const float kR = (softWinId2 ? 0.045f : 0.068f) * id2LagScale;
      const float kP = (softWinNow ? 0.020f : 0.026f) * WRIST_PITCH_GAIN_SCALE;
      if (kR > 0.0f && fabsf(gSpoonRollLPF) > 1.5f) {
        gRollInt = constrain(gRollInt + gSpoonRollLPF * kR, -110.0f, 110.0f);
      }
      if (!id3Lagging && fabsf(wristPitchCtrl) > 1.5f) {
        gPitchInt = constrain(gPitchInt + wristPitchCtrl * kP, -110.0f, 110.0f);
      }
    } else if (scoopingOpenLoop) {
      gRollInt  = 0.0f;
      gPitchInt = 0.0f;
    }
    if (gArmed && !gPaused) {
      // Freewheel + Bidirectional Yaw-Trend Pulse Assist on ID1:
      // Normally Torque=0 (zero resistance, hand moves freely!).
      // When user initiates horizontal bend/extend (|Yaw| > 25 deg/s), ID1 engages for 350ms
      // to push smoothly in that exact direction, then immediately releases (Torque=0) + 280ms cooldown.
      if (gEatPhase != EAT_IDLE) {
        // ID1 Pure Fixed Trajectory (420 steps/s) + Forearm Scoop Dip + Elbow Inward Pull + Lift + MPU live leveling
        uint32_t el = millis() - gEatPhaseStart;
        const int16_t scoopPullPos=route153.pull;
        if (gEatPhase == EAT_TO_REST) {
          gTargetPos[0] = route153.rest;
          gScoopOffsetNow = 0.0f;
          if(el>=route153.deadline(route153.start,route153.rest,3500)){lock125("waypoint timeout");return;}
          if(track154.ready(gEatPhase,millis())){
            gEatPhase = EAT_TO_BOWL;
            gEatPhaseStart = nowMs;
            gTargetPos[0] = route153.bowl;
            if (Serial) Serial.println("[EAT] Phase 1: Reached REST, moving to BOWL...");
          }
        } else if (gEatPhase == EAT_TO_BOWL) {
          gTargetPos[0] = route153.bowl;
          if(el>=route153.deadline(route153.rest,route153.bowl,3500)){lock125("waypoint timeout");return;}
          if(el>=1000 && track154.ready(gEatPhase,millis())){
            gEatPhase = EAT_SCOOP_DIP;
            gEatPhaseStart = nowMs;
            gScoopBasePos1 = gPresentPos[1];
            gLevelBasePos[1] = gPresentPos[1];
            gRollInt = 0.0f;
            if (Serial) Serial.printf("[EAT] Phase 2: Open-loop Forearm SCOOP DIP (%.0f deg from pos=%d, balance OFF)...\n", gScoopAngleDeg, gScoopBasePos1);
          }
        } else if (gEatPhase == EAT_SCOOP_DIP) {
          gTargetPos[0] = route153.bowl;
          float frac = constrain((float)el / 850.0f, 0.0f, 1.0f);
          gScoopOffsetNow = gScoopAngleDeg * frac;
          gRollInt = 0.0f;
          if (el >= 1100) {
            gEatPhase = EAT_SCOOP_PULL;
            gEatPhaseStart = nowMs;
            if (Serial) Serial.printf("[EAT] Phase 3: Elbow INWARD SCOOP PULL (%d -> %d)...\n", route153.bowl, scoopPullPos);
          }
        } else if (gEatPhase == EAT_SCOOP_PULL) {
          gTargetPos[0] = scoopPullPos;
          gScoopOffsetNow = gScoopAngleDeg; // keep dipped while pulling inward through food!
          gRollInt = 0.0f;
          if(el>=route153.deadline(route153.bowl,route153.pull,2000)){lock125("scoop timeout");return;}
          if(el>=1500 && track154.ready(gEatPhase,millis())){
            gEatPhase = EAT_SCOOP_LIFT;
            gEatPhaseStart = nowMs;
            if (Serial) Serial.println("[EAT] Phase 4: Forearm SCOOP LIFT back to level (0 deg)...");
          }

        } else if (gEatPhase == EAT_SCOOP_LIFT) {
          gTargetPos[0] = scoopPullPos;
          float frac = 1.0f - constrain((float)el / 850.0f, 0.0f, 1.0f);
          gScoopOffsetNow = gScoopAngleDeg * frac;
          gRollInt = 0.0f;
          if (el >= 1100) {
            gScoopOffsetNow = 0.0f;
            gEatPhase = EAT_TO_MOUTH;
            gEatPhaseStart = nowMs;
            if (Serial) Serial.println("[EAT] Phase 5: Moving ID1 slowly to MOUTH...");
          }
        } else if (gEatPhase == EAT_TO_MOUTH) {
          gTargetPos[0] = route153.mouth;
          gScoopOffsetNow = 0.0f;
          if(el>=route153.deadline(route153.pull,route153.mouth,4200)){lock125("waypoint timeout");return;}
          if(el>=1800 && track154.ready(gEatPhase,millis())){
            gEatPhase = EAT_HOLD_MOUTH;
            gEatPhaseStart = nowMs;
            if (Serial) Serial.println("[EAT] Phase 6: Holding at MOUTH (2.5s)...");
          }
        } else if (gEatPhase == EAT_HOLD_MOUTH) {
          gTargetPos[0] = route153.mouth;
          gScoopOffsetNow = 0.0f;
          if (el >= 2500) {
            gEatPhase = EAT_RETURN_BOWL;
            gEatPhaseStart = nowMs;
            if (Serial) Serial.println("[EAT] Phase 7: Returning ID1 to REST...");
          }
        } else if (gEatPhase == EAT_RETURN_BOWL) {
          gTargetPos[0] = route153.rest;
          gScoopOffsetNow = 0.0f;
          if(el>=route153.deadline(route153.mouth,route153.rest,6500)){lock125("rest timeout");return;}
          if(el>=1500 && track154.ready(gEatPhase,millis())){
            if(disarmElbowOnly("single eat cycle complete -> rest") && active125==0)finish125(2);
          }
        }
      } else if (gElbowPulseActive) {
        if (nowMs >= gElbowPulseEndMs || abs(gPresentPos[0] - gTargetPos[0]) < 25) {
          stsSetTorqueEnable(axes[0].id, false);
          gElbowPulseActive = false;
          gElbowCooldownUntilMs = nowMs + 280;
        }
      } else {
        gElbowTarget = (float)gPresentPos[0];
        gTargetPos[0] = gPresentPos[0];
        float gz = mpuForearm.yawRate;
        if (nowMs >= gElbowCooldownUntilMs && fabsf(gz) > 10.0f) {
          float dir = (gz > 0.0f) ? 1.0f : -1.0f;
          int16_t pulseSteps = (int16_t)lroundf(axes[0].sign * dir * 340.0f);
          gTargetPos[0] = (int16_t)constrain((int32_t)gPresentPos[0] + pulseSteps,
                                             (int32_t)axes[0].minPos, (int32_t)axes[0].maxPos);
          gElbowTarget = (float)gTargetPos[0];
          stsSetTorqueLimit(axes[0].id, 600);
          stsSetTorqueEnable(axes[0].id, true);
          stsMove(axes[0].id, gTargetPos[0], 1800, 80);
          gElbowPulseActive = true;
          gElbowPulseEndMs = nowMs + 350;
          if (Serial.availableForWrite() >= 48) {
            Serial.printf("[ELBOW] PULSE gz=%.1f -> T1=%d\n", gz, gTargetPos[0]);
          }
        }
      }
    } else {
      if (gElbowPulseActive) {
        stsSetTorqueEnable(axes[0].id, false);
        gElbowPulseActive = false;
      }
      gElbowTarget = (float)gPresentPos[0];
      gTargetPos[0] = gPresentPos[0];
    }

    if (scoopingOpenLoop && !gPaused) {
      // Balance OFF during scoop dip & scoop pull: forearm rotates smoothly open-loop from gScoopBasePos1 with <=35 steps/10ms slew limit
      int16_t scoopDes = (int16_t)lroundf(gScoopBasePos1 - axes[1].sign * gScoopOffsetNow * axes[1].gain);
      scoopDes = constrain(scoopDes, axes[1].minPos, axes[1].maxPos);
      int16_t d1 = scoopDes - gTargetPos[1];
      if (d1 > 35)  scoopDes = (int16_t)(gTargetPos[1] + 35);
      if (d1 < -35) scoopDes = (int16_t)(gTargetPos[1] - 35);
      gTargetPos[1] = scoopDes;
    } else if ((gArmed || gLevelArmed) && !gPaused) {
      float assistK = (float)gAssistPct * 0.01f;
      // Pure Spoon-MPU (0x68) critically-damped incremental gimbal anchored to bumpless gLevelBasePos[i] (V2.2)
      static float prevSpoonRoll = 0.0f, prevWristPitch = 0.0f;
      float rollDot      = (gSpoonRollLPF - prevSpoonRoll) * 100.0f;
      float pitchDot     = (wristPitchCtrl - prevWristPitch) * 100.0f;
      prevSpoonRoll      = gSpoonRollLPF;
      prevWristPitch     = wristPitchCtrl;
      float rawSpoonRoll = gSpoonRollLPF - gScoopOffsetNow;
      float spoonErrRoll = (fabsf(rawSpoonRoll) <= 1.5f && fabsf(gScoopOffsetNow) < 0.5f) ? 0.0f : rawSpoonRoll;
      float wristErr     = (fabsf(wristPitchCtrl) <= 1.5f) ? 0.0f : wristPitchCtrl;
      float forearmDeg = 0.0f, wristDeg = 0.0f;
      const bool softWinFast = (nowMs < gLevelSoftUntilMs) && ((gLevelSoftUntilMs - nowMs) > 450UL);
      int16_t maxStepArr[3] = {0, 0, 0};
      if (standbyLevel) {
        // V2.5.1 Standby-Only: continuous soft-deadband lead + real-dt rate damping (0 limit cycle, faster 10ms settle)
        const bool softWinStby2 = (nowMs < gLevelSoftUntilMs) && ((gLevelSoftUntilMs - nowMs) > 600UL);
        const float softRollOut  = softDeadband(rawSpoonRoll,   1.5f);
        const float softPitchOut = softDeadband(wristPitchCtrl, 1.5f);
        float rollDamp  = (fabsf(rollDotCtrl)  > 6.0f && softRollOut  != 0.0f) ? constrain(rollDotCtrl  * 0.032f, -6.0f, 6.0f) : 0.0f;
        const float pitchRateWeight = pitchDotCtrl * pitchDotCtrl /
                                      (pitchDotCtrl * pitchDotCtrl + 36.0f);
        const float pitchErrWeight = fabsf(softPitchOut) / (fabsf(softPitchOut) + 1.5f);
        float pitchDamp = constrain(pitchDotCtrl * 0.032f, -6.0f, 6.0f)
                          * pitchRateWeight * pitchErrWeight;
        forearmDeg    = constrain((softRollOut  * 0.24f + gRollInt  + rollDamp)  * assistK, -110.0f, 110.0f);
        wristDeg      = constrain((softPitchOut * 0.18f + gPitchInt + pitchDamp) * assistK, -110.0f, 110.0f);
        maxStepArr[1] = (int16_t)lroundf((softWinStby2 ? 60.0f : 110.0f) * dtScale);
        maxStepArr[2] = (int16_t)lroundf((softWinStby2 ? 35.0f : 70.0f)  * dtScale);
      } else {
        // Eating phase (gArmed): 100% preserved V2.3.1 output
        float rollDamp  = (fabsf(rollDot) > 6.0f && fabsf(rawSpoonRoll) > 1.5f) ? constrain(rollDot * 0.032f, -6.0f, 6.0f) : 0.0f;
        const float pitchRateWeight = pitchDot * pitchDot / (pitchDot * pitchDot + 64.0f);
        const float pitchErrWeight = fabsf(wristErr) / (fabsf(wristErr) + 1.5f);
        float pitchDamp = constrain(pitchDot * 0.025f, -5.0f, 5.0f)
                          * pitchRateWeight * pitchErrWeight;
        forearmDeg    = constrain((spoonErrRoll * 0.22f + gRollInt + rollDamp) * assistK, -110.0f, 110.0f);
        wristDeg      = constrain((wristErr * 0.15f + gPitchInt + pitchDamp) * assistK, -110.0f, 110.0f);
        maxStepArr[1] = (int16_t)(softWinFast ? 50 : 90);
        maxStepArr[2] = (int16_t)((nowMs < gLevelSoftUntilMs) ? 35 : 55);
      }
      float cmdDeg[3]    = {0.0f, forearmDeg, wristDeg};
      for (int i = 1; i < 3; ++i) {
        int16_t desired = (int16_t)lroundf(gLevelBasePos[i] + axes[i].sign * cmdDeg[i] * axes[i].gain);
        desired = constrain(desired, axes[i].minPos, axes[i].maxPos);
        int16_t delta = desired - gTargetPos[i];
        if (delta > maxStepArr[i])  desired = (int16_t)(gTargetPos[i] + maxStepArr[i]);
        if (delta < -maxStepArr[i]) desired = (int16_t)(gTargetPos[i] - maxStepArr[i]);
        gTargetPos[i] = desired;
      }
    }

    if (gArmed || gLevelArmed) {
      // Round-robin feedback read (1 servo per 10ms tick -> 33Hz overload/pos check, zero 100Hz bus stall!)
      static uint8_t fbIdx = 0;
      const int startIdx = gArmed ? 0 : 1;
      if (fbIdx < startIdx || fbIdx >= 3) fbIdx = (uint8_t)startIdx;
      {
        int i = fbIdx;
        int16_t pos; uint16_t load; int16_t loadS = 0; float v; uint8_t t;
        if(active125==0 || gEatPhase!=EAT_IDLE)gServoOnline[i]=false;
        if (stsReadFeedback(axes[i].id, pos, load, v, t, &loadS)) {
          gServoOnline[i] = true;
          if(i==0 && gEatPhase!=EAT_IDLE){
            if(!track154.push(pos,seen153,route153.speed)){lock125("elbow discontinuity");return;}
            pos=track154.pos;
            const bool returning=gEatPhase==EAT_RETURN_BOWL;
            const bool atRest=(gEatPhase==EAT_TO_REST)||returning;
            const bool moving=atRest || gEatPhase==EAT_TO_BOWL || gEatPhase==EAT_SCOOP_PULL || gEatPhase==EAT_TO_MOUTH;
            const int goal=atRest?route153.rest:gEatPhase==EAT_TO_BOWL?route153.bowl:gEatPhase==EAT_SCOOP_PULL?route153.pull:route153.mouth;
            track154.observe(gEatPhase,goal,atRest?15:gEatPhase==EAT_TO_BOWL?50:35,
              moving && !gPaused && (!returning || seen153-gEatPhaseStart>=1500));
          }
          if (gDiagPrevFbMs[i] != 0 && nowMs > gDiagPrevFbMs[i]) {
            const float fbDt = (float)(nowMs - gDiagPrevFbMs[i]) * 0.001f;
            if (fbDt >= 0.005f && fbDt <= 0.5f) {
              const float instFbSpd = fabsf((float)(pos - gDiagPrevFbPos[i]) / fbDt);
              if (instFbSpd > gDiagPeakFbSpd[i]) gDiagPeakFbSpd[i] = instFbSpd;
            }
          }
          gDiagPrevFbPos[i] = pos;
          gDiagPrevFbMs[i]  = nowMs;
          gPresentPos[i]  = pos;
          gLoadAbs[i]     = load;
          gLoadSigned[i]  = loadS;
          if (load > OVERLOAD_THRESHOLD) {
            if (gOverloadStart[i] == 0) gOverloadStart[i] = nowMs;
            else if (nowMs - gOverloadStart[i] >= OVERLOAD_TIMEOUT_MS) {
              disarmAll("overload >0.5s");
            }
          } else {
            gOverloadStart[i] = 0;
          }
        }
        if(gEatPhase!=EAT_IDLE && i==0 && !route153.inside(gPresentPos[0])){lock125("elbow range");return;}
        if((active125==0 || gEatPhase!=EAT_IDLE) && !gServoOnline[i]){lock125("lost feedback");return;}
        fbIdx = (uint8_t)((fbIdx + 1) % 3);
      }
      if ((gArmed || gLevelArmed) && !gPaused) {
        if (gArmed) {
          if (gEatPhase != EAT_IDLE) {
            stsMove(axes[0].id, gTargetPos[0], route153.speed, 30);
          } else if (gElbowPulseActive) {
            stsMove(axes[0].id, gTargetPos[0], 1600, 70);
          }
        }
        // Anti-jitter hysteresis + smooth soft-start ramp (V2.5.1: Standby 200ms soft-start & acc=180; eating & scoop 100% V2.3.1!)
        const bool softWindow   = (nowMs < gLevelSoftUntilMs);
        const bool softWinFast  = (nowMs < gLevelSoftUntilMs) && ((gLevelSoftUntilMs - nowMs) > 450UL);
        const bool softWinStby3 = (nowMs < gLevelSoftUntilMs) && ((gLevelSoftUntilMs - nowMs) > 600UL);
        const uint16_t spd2 = standbyLevel
          ? (softWinStby3 ? (uint16_t)min((int)gLevelSpeed, 2000) : gLevelSpeed)
          : (scoopingOpenLoop ? (softWindow ? 900 : gLevelSpeed) : (softWinFast ? (uint16_t)min((int)gLevelSpeed, 1800) : gLevelSpeed));
        const uint8_t  acc2 = standbyLevel
          ? (softWinStby3 ? 85 : 180)
          : (scoopingOpenLoop ? (softWindow ? 45 : 110) : (softWinFast ? 75 : 150));
        const int16_t  hyst2 = standbyLevel ? 4 : (scoopingOpenLoop ? 6 : 4);
        const uint16_t spd3 = standbyLevel
          ? (softWinStby3 ? (uint16_t)min((int)gLevelSpeed, 2000) : (uint16_t)min((int)gLevelSpeed, 2600))
          : (softWindow ? 900 : (uint16_t)min((int)gLevelSpeed, 2600));
        const uint8_t  acc3 = standbyLevel
          ? (softWinStby3 ? 85 : 180)
          : (softWindow ? 45 : 110);
        const int16_t  hyst3 = standbyLevel ? 3 : 5;
        const float tr1 = fabsf((float)(gTargetPos[1] - gDiagPrevTgt[1]) / ctrlDt);
        const float tr2 = fabsf((float)(gTargetPos[2] - gDiagPrevTgt[2]) / ctrlDt);
        if (tr1 > gDiagPeakTgtRate[1]) gDiagPeakTgtRate[1] = tr1;
        if (tr2 > gDiagPeakTgtRate[2]) gDiagPeakTgtRate[2] = tr2;
        if (fabsf(gSpoonRollLPF)  > gDiagPeakErr[1]) gDiagPeakErr[1] = fabsf(gSpoonRollLPF);
        if (fabsf(wristPitchCtrl) > gDiagPeakErr[2]) gDiagPeakErr[2] = fabsf(wristPitchCtrl);
        gDiagPrevTgt[1] = gTargetPos[1];
        gDiagPrevTgt[2] = gTargetPos[2];
        if (abs(gTargetPos[1] - gLastSentPos[1]) >= hyst2) {
          gLastSentPos[1] = gTargetPos[1];
          stsMove(axes[1].id, gTargetPos[1], spd2, acc2);
        }
        if (abs(gTargetPos[2] - gLastSentPos[2]) >= hyst3) {
          gLastSentPos[2] = gTargetPos[2];
          stsMove(axes[2].id, gTargetPos[2], spd3, acc3);
        }
        // Low-frequency (2Hz) non-blocking window-peak read-only diagnostics with exact snprintf length check & fbAge
        static uint32_t gLastDiagMs = 0;
        if (standbyLevel && (nowMs - gLastDiagMs >= 500)) {
          gLastDiagMs = nowMs;
          const uint32_t age2 = (gDiagPrevFbMs[1] == 0) ? 9999UL : (nowMs - gDiagPrevFbMs[1]);
          const uint32_t age3 = (gDiagPrevFbMs[2] == 0) ? 9999UL : (nowMs - gDiagPrevFbMs[2]);
          char diagBuf[168];
          const int diagLen = snprintf(diagBuf, sizeof(diagBuf),
            "[STBY] dt=%lu/%lums pkE=%.1f/%.1f ID2(t%.0f/f%.0f/c%u/a%lu) ID3(t%.0f/f%.0f/c%u/a%lu) ast=%u%%\n",
            (unsigned long)ctrlDtMs, (unsigned long)gDiagMaxDtMs,
            gDiagPeakErr[1], gDiagPeakErr[2],
            gDiagPeakTgtRate[1], gDiagPeakFbSpd[1], (unsigned)spd2, (unsigned long)age2,
            gDiagPeakTgtRate[2], gDiagPeakFbSpd[2], (unsigned)spd3, (unsigned long)age3,
            (unsigned)gAssistPct);
          if (diagLen > 0 && diagLen < (int)sizeof(diagBuf) && Serial.availableForWrite() >= diagLen) {
            Serial.write((const uint8_t*)diagBuf, (size_t)diagLen);
          }
          gDiagMaxDtMs = 10;
          gDiagPeakTgtRate[1] = gDiagPeakTgtRate[2] = 0.0f;
          gDiagPeakFbSpd[1]   = gDiagPeakFbSpd[2]   = 0.0f;
          gDiagPeakErr[1]     = gDiagPeakErr[2]     = 0.0f;
        }
      }
    }
  }

  // 5. Telemetry Output (CSV @ 10 Hz or Human-Readable @ 2 Hz, non-blocking if USB closed)
  if (gCsvLog && nowMs - gLastPrintMs >= 100) {
    gLastPrintMs = nowMs;
    if (Serial.availableForWrite() >= 64) {
      Serial.printf("%lu,%s,%d,%.2f,%.2f,%.2f,%.2f,%d,%d,%d,%u,%u,%u\n",
        (unsigned long)nowMs, gArmed ? "ON" : "OFF", gPaused ? 1 : 0,
        mpuSpoon.rollFilt, mpuSpoon.pitchFilt,
        mpuForearm.rollFilt, mpuForearm.pitchFilt,
        gPresentPos[0], gPresentPos[1], gPresentPos[2],
        gLoadAbs[0], gLoadAbs[1], gLoadAbs[2]);
    }
  } else if (gStreamStatus && nowMs - gLastPrintMs >= 500) {
    gLastPrintMs = nowMs;
    if (Serial.availableForWrite() >= 64) {
      Serial.printf("[%s|%s] Spoon: R=%.1f P=%.1f | Forearm: R=%.1f P=%.1f Y=%.0f L1=%d | T:[%d,%d,%d]\n",
        gArmed ? "ARMED" : (gLevelArmed ? "LEVEL" : "SAFE "), gPaused ? "PAUSE" : "RUN  ",
        mpuSpoon.rollFilt, mpuSpoon.pitchFilt,
        mpuForearm.rollFilt, mpuForearm.pitchFilt, mpuForearm.yawRate, gLoadSigned[0],
        gTargetPos[0], gTargetPos[1], gTargetPos[2]);
    }
  }
}
