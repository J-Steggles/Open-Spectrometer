// Core 0: Serial commands, EEPROM flash persistence, safe-park lock, LED, 20 ms ADC
// Core 1: Deterministic A4988 + 28BYJ-48 half-step motion engine with persistent hard limits
//
// WIRING NOTE FOR HALF-STEP MODE:
//   GP4 (PIN_MS) -> A4988 MS1 ONLY (disconnect MS2; leave MS2 and MS3 unconnected/LOW)

#include <Arduino.h>
#include <EEPROM.h>
#include <stddef.h>
#include <stdlib.h>
#include <string.h>

// Give Core 0 and Core 1 separate 8 KB stacks for safe multicore + EEPROM operation
bool core1_separate_stack = true;

// --- Core 0 Pins ---
const int PIN_STAGE1   = 26;    // GP26 / ADC0 (Physical Pin 31)
const int PIN_STAGE2   = 27;    // GP27 / ADC1 (Physical Pin 32)
const int LED_CTRL_PIN = 15;    // GP15 (Physical Pin 20) -> NPN transistor base resistor
const int PIN_SMPS_PWM = 23;    // Standard Pico 2 ONLY (comment out on Pico 2 W)

// --- Core 1 Motor Pins ---
const int PIN_STEP = 2;         // GP2 (Physical Pin 4) -> A4988 STEP
const int PIN_DIR  = 3;         // GP3 (Physical Pin 5) -> A4988 DIR
const int PIN_MS   = 4;         // GP4 (Physical Pin 6) -> A4988 MS1 ONLY (HIGH = Half-step)

// --- 28BYJ-48 Motion & Safety Constants (Half-Step Mode) ---
const int32_t  FULL_STEPS_PER_REV     = 2048;   // Change to 2038 if gearbox is 63.68:1
const int32_t  MICROSTEPS             = 1;      // Half-step via MS1=HIGH, MS2/MS3=LOW (0.088 deg/step)
const float    SEC_PER_REV            = 20.0f;  // Smooth high-torque cruise (~410 half-steps/s)
const float    DEFAULT_SAFE_DEG       = 20.0f;  // Initial +/- limit before custom calibration
const float    ABS_CEILING_DEG        = 45.0f;  // Hard compile-time ceiling for LIMITS command
const int32_t  MAX_RECOVERY_JOG_STEPS = 40;     // Max half-steps per JOG while locked (~3.5 deg)
const int32_t  BACKLASH_STEPS         = 40;     // Rewind slack before forward sweeps (~3.5 deg)
const int32_t  BOUND_MARGIN_STEPS     = 24;     // Padding around detected spectrum edges (~2.1 deg)
const uint32_t STEP_SETTLE_MS         = 5;      // Mirror + 10 MOhm stage settle time per scan step
const uint32_t TURNAROUND_PAUSE_MS    = 50;     // Settle delay after reversing direction
const uint32_t LED_SETTLE_MS          = 60;     // Settle delay for 10 MOhm stage after LED toggle

const int32_t  STEPS_PER_REV      = FULL_STEPS_PER_REV * MICROSTEPS;                               // 4096
const int32_t  DEFAULT_SAFE_STEPS = (int32_t)((DEFAULT_SAFE_DEG / 360.0f) * STEPS_PER_REV + 0.5f); // 228
const int32_t  ABS_CEILING_STEPS  = (int32_t)((ABS_CEILING_DEG  / 360.0f) * STEPS_PER_REV + 0.5f); // 512
const uint32_t CRUISE_INTERVAL_US = (uint32_t)((SEC_PER_REV * 1000000.0f) / STEPS_PER_REV + 0.5f); // 2441
const uint32_t START_INTERVAL_US  = 6500;       // Gentle start (~285 Hz, well below 600 Hz pull-in)
const int32_t  RAMP_STEPS         = 50;         // Acceleration/deceleration ramp length (half-steps)

const float VREF = 3.30f;

// --- Flash Persistence Layout ---
// Bumped to version 2 so older Full-step flash data safely invalidates and boots LOCKED once
const uint32_t FLASH_MAGIC   = 0x53504543UL;    // "SPEC"
const uint16_t FLASH_VERSION = 2;

struct PersistData {
  uint32_t magic;
  uint16_t version;
  uint8_t  boundsValid;
  uint8_t  parkedCleanly;
  int32_t  minSafeStep;
  int32_t  maxSafeStep;
  int32_t  scanStartStep;
  int32_t  scanEndStep;
  float    signalThresholdV;
  uint32_t checksum;
};

// --- Shared Core 0 <-> Core 1 State ---
volatile int32_t currentStep      = 0;
volatile int32_t minSafeStep      = -DEFAULT_SAFE_STEPS;
volatile int32_t maxSafeStep      =  DEFAULT_SAFE_STEPS;
volatile int32_t cmdTargetStep    = 0;
volatile bool    cmdEnforceLimits = true;
volatile bool    cmdGo            = false;
volatile bool    cmdAbort         = false;
volatile bool    cmdZero          = false;
volatile bool    motorBusy        = false;
volatile bool    limitHitFlag     = false;

static inline void memBarrier() {
  __asm__ volatile("dmb" ::: "memory");
}

static inline int32_t clampStep(int32_t s) {
  int32_t lo = minSafeStep;
  int32_t hi = maxSafeStep;
  if (s > hi) return hi;
  if (s < lo) return lo;
  return s;
}

static inline float stepToDeg(int32_t s) {
  return (s * 360.0f) / (float)STEPS_PER_REV;
}

// --- Core 0 Spectrometer State ---
bool    positionTrusted  = false;   // Unlocked only if cleanly parked on boot or after ZERO
bool    flashParkedFlag  = false;   // Mirrors parkedCleanly currently committed to flash
bool    ledState         = false;
bool    boundsValid      = false;
int32_t scanStartStep    = 0;
int32_t scanEndStep      = 0;
float   darkBaselineV    = 0.0f;
float   signalThresholdV = 0.15f;

char    rxBuf[64];
uint8_t rxLen = 0;

// ==================== FLASH PERSISTENCE HELPERS (CORE 0 ONLY) ====================
uint32_t computeChecksum(const PersistData &d) {
  const uint8_t *p = reinterpret_cast<const uint8_t *>(&d);
  size_t len = offsetof(PersistData, checksum);
  uint32_t hash = 2166136261UL;
  for (size_t i = 0; i < len; i++) {
    hash ^= p[i];
    hash *= 16777619UL;
  }
  return hash;
}

bool isMotorMoving() {
  memBarrier();
  return cmdGo || motorBusy;
}

bool saveFlash(bool parked) {
  if (isMotorMoving()) {
    Serial.println("ERR,FLASH_BUSY,Motor must be stationary before flash write");
    return false;
  }

  PersistData d;
  memset(&d, 0, sizeof(d));
  d.magic            = FLASH_MAGIC;
  d.version          = FLASH_VERSION;
  d.boundsValid      = boundsValid ? 1 : 0;
  d.parkedCleanly    = parked ? 1 : 0;
  d.minSafeStep      = minSafeStep;
  d.maxSafeStep      = maxSafeStep;
  d.scanStartStep    = scanStartStep;
  d.scanEndStep      = scanEndStep;
  d.signalThresholdV = signalThresholdV;
  d.checksum         = computeChecksum(d);

  EEPROM.put(0, d);
  bool ok = EEPROM.commit();
  if (ok) {
    flashParkedFlag = parked;
  } else {
    Serial.println("ERR,FLASH_COMMIT_FAILED");
  }
  return ok;
}

void loadFlash() {
  PersistData d;
  EEPROM.get(0, d);

  bool valid = (d.magic == FLASH_MAGIC) &&
               (d.version == FLASH_VERSION) &&
               (d.checksum == computeChecksum(d)) &&
               (d.minSafeStep < 0) &&
               (d.maxSafeStep > 0) &&
               (d.minSafeStep >= -ABS_CEILING_STEPS) &&
               (d.maxSafeStep <=  ABS_CEILING_STEPS) &&
               (d.signalThresholdV >= 0.005f) &&
               (d.signalThresholdV <= 3.0f);

  if (!valid) {
    minSafeStep      = -DEFAULT_SAFE_STEPS;
    maxSafeStep      =  DEFAULT_SAFE_STEPS;
    boundsValid      = false;
    scanStartStep    = 0;
    scanEndStep      = 0;
    signalThresholdV = 0.15f;
    positionTrusted  = false;
    flashParkedFlag  = false;
    memBarrier();
    return;
  }

  minSafeStep      = d.minSafeStep;
  maxSafeStep      = d.maxSafeStep;
  signalThresholdV = d.signalThresholdV;

  if (d.boundsValid &&
      d.scanStartStep >= minSafeStep &&
      d.scanEndStep <= maxSafeStep &&
      d.scanStartStep < d.scanEndStep) {
    boundsValid   = true;
    scanStartStep = d.scanStartStep;
    scanEndStep   = d.scanEndStep;
  } else {
    boundsValid   = false;
    scanStartStep = 0;
    scanEndStep   = 0;
  }

  if (d.parkedCleanly == 1) {
    positionTrusted = true;
    flashParkedFlag = true;
  } else {
    positionTrusted = false;
    flashParkedFlag = false;
  }
  memBarrier();
}

void markUnparkedIfNeeded() {
  if (positionTrusted && flashParkedFlag) {
    saveFlash(false);
  }
}

// ==================== MOTION HELPERS (CORE 0) ====================
void reportLimitIfHit() {
  memBarrier();
  if (limitHitFlag) {
    limitHitFlag = false;
    Serial.print("WARN,LIMIT_HIT,step=");
    Serial.print(currentStep);
    Serial.print(",min_safe=");
    Serial.print(minSafeStep);
    Serial.print(",max_safe=");
    Serial.println(maxSafeStep);
  }
}

void requestAbort() {
  cmdGo = false;
  memBarrier();
  cmdAbort = true;
  memBarrier();
  uint32_t t0 = millis();
  while ((cmdAbort || motorBusy) && (uint32_t)(millis() - t0) < 200UL) {
    delayMicroseconds(200);
  }
}

void requestZero() {
  if (isMotorMoving()) {
    Serial.println("ERR,BUSY,Stop motor before ZERO");
    return;
  }
  cmdZero = true;
  memBarrier();
  uint32_t t0 = millis();
  while (cmdZero && (uint32_t)(millis() - t0) < 200UL) {
    delayMicroseconds(200);
  }
  positionTrusted = true;
  boundsValid     = false;
  saveFlash(true);
  Serial.println("OK,ZERO,step=0,unlocked=1,parked=1,bounds_cleared=1");
}

bool startMoveTo(int32_t target, bool recoveryJog = false) {
  if (!recoveryJog) {
    if (!positionTrusted) {
      Serial.println("ERR,LOCKED,Unclean shutdown. Carefully JOG to neutral and send ZERO");
      return false;
    }
    int32_t clamped = clampStep(target);
    if (clamped != target) {
      Serial.print("WARN,CLAMPED,requested=");
      Serial.print(target);
      Serial.print(",clamped=");
      Serial.println(clamped);
    }
    if (clamped == currentStep) return true;

    markUnparkedIfNeeded();
    cmdEnforceLimits = true;
    cmdTargetStep    = clamped;
    memBarrier();
    cmdGo = true;
    memBarrier();
    return true;
  }

  // Locked recovery jog: strictly capped to +/-MAX_RECOVERY_JOG_STEPS per command
  int32_t delta = target - currentStep;
  if (delta >  MAX_RECOVERY_JOG_STEPS) delta =  MAX_RECOVERY_JOG_STEPS;
  if (delta < -MAX_RECOVERY_JOG_STEPS) delta = -MAX_RECOVERY_JOG_STEPS;
  if (delta == 0) return true;

  cmdEnforceLimits = false;
  cmdTargetStep    = currentStep + delta;
  memBarrier();
  cmdGo = true;
  memBarrier();
  return true;
}

void setLed(bool on) {
  ledState = on;
  digitalWrite(LED_CTRL_PIN, on ? HIGH : LOW);
}

// ==================== ADC & SERIAL STOP POLLING ====================
void readAveraged20ms(float &v1, float &v2) {
  uint32_t sum1 = 0;
  uint32_t sum2 = 0;
  uint32_t count = 0;
  uint32_t start = micros();

  while ((uint32_t)(micros() - start) < 20000UL) {
    sum1 += analogRead(PIN_STAGE1);
    sum2 += analogRead(PIN_STAGE2);
    count++;
  }

  if (count == 0) count = 1;
  v1 = (sum1 / (float)count) * (VREF / 4095.0f);
  v2 = (sum2 / (float)count) * (VREF / 4095.0f);
}

bool checkEmergencyStop() {
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '!') {
      rxLen = 0;
      requestAbort();
      Serial.println("OK,STOPPED");
      return true;
    }
    if (c == '\r' || c == '\n') {
      if (rxLen > 0) {
        rxBuf[rxLen] = '\0';
        rxLen = 0;
        if (strcasecmp(rxBuf, "STOP") == 0) {
          requestAbort();
          Serial.println("OK,STOPPED");
          return true;
        }
      }
    } else if (rxLen < sizeof(rxBuf) - 1) {
      rxBuf[rxLen++] = c;
    }
  }
  return false;
}

bool waitForMove() {
  while (isMotorMoving()) {
    if (checkEmergencyStop()) return false;
    delay(2);
  }
  reportLimitIfHit();
  return true;
}

// ==================== HIGH-LEVEL SPECTROMETER ROUTINES ====================
void printHelp() {
  Serial.println("COMMANDS (Half-Step Mode: 4096 steps/rev, 0.088 deg/step):");
  Serial.println("  STATUS          - Show lock/park state, limits, bounds, and live ADC");
  Serial.println("  JOG steps       - Relative move (capped to +/-40 half-steps if LOCKED)");
  Serial.println("  GOTO step       - Absolute move inside saved min/max limits");
  Serial.println("  ZERO            - Set stationary neutral 0, unlock, and save to flash");
  Serial.println("  LIMITS deg      - Set symmetric +/-deg hard limits and save to flash");
  Serial.println("  SET_MIN         - Save current negative step as hard min limit");
  Serial.println("  SET_MAX         - Save current positive step as hard max limit");
  Serial.println("  LED 1|0         - Turn 5V LED on or off");
  Serial.println("  THRESH volts    - Set Stage2 threshold above dark baseline (saved)");
  Serial.println("  FIND_BOUNDS     - Detect spectrum edges inside limits and save to flash");
  Serial.println("  SCAN [n]        - Run n step-and-measure forward sweeps (default 1)");
  Serial.println("  PARK            - Return to 0, LED off, mark safe for power-off");
  Serial.println("  FACTORY_RESET   - Reset flash defaults and lock until ZERO");
  Serial.println("  STOP or !       - Immediate emergency stop");
}

void printStatus() {
  float v1 = 0.0f, v2 = 0.0f;
  readAveraged20ms(v1, v2);
  int32_t pos = currentStep;
  Serial.print("STATUS,trusted=");
  Serial.print(positionTrusted ? 1 : 0);
  Serial.print(",parked=");
  Serial.print(flashParkedFlag ? 1 : 0);
  Serial.print(",step=");
  Serial.print(pos);
  Serial.print(",deg=");
  Serial.print(stepToDeg(pos), 2);
  Serial.print(",min_safe=");
  Serial.print(minSafeStep);
  Serial.print(",max_safe=");
  Serial.print(maxSafeStep);
  Serial.print(",led=");
  Serial.print(ledState ? 1 : 0);
  Serial.print(",bounds_valid=");
  Serial.print(boundsValid ? 1 : 0);
  Serial.print(",start=");
  Serial.print(scanStartStep);
  Serial.print(",end=");
  Serial.print(scanEndStep);
  Serial.print(",thresh_V=");
  Serial.print(signalThresholdV, 4);
  Serial.print(",Stage1_V=");
  Serial.print(v1, 4);
  Serial.print(",Stage2_V=");
  Serial.println(v2, 4);
}

void runPark() {
  if (!positionTrusted) {
    Serial.println("ERR,LOCKED,Cannot PARK while locked. JOG to neutral and send ZERO");
    return;
  }
  setLed(false);
  if (currentStep != 0) {
    if (!startMoveTo(0)) return;
    if (!waitForMove()) return;
  }
  if (saveFlash(true)) {
    Serial.println("OK,PARKED,step=0,led=0,safe_to_power_off=1");
  }
}

void runFindBounds() {
  if (!positionTrusted) {
    Serial.println("ERR,LOCKED,JOG to neutral and send ZERO before FIND_BOUNDS");
    return;
  }
  Serial.println("INFO,FIND_BOUNDS_START");

  setLed(false);
  delay(LED_SETTLE_MS);
  if (checkEmergencyStop()) return;

  float darkSum = 0.0f;
  for (int i = 0; i < 5; i++) {
    float v1 = 0.0f, v2 = 0.0f;
    readAveraged20ms(v1, v2);
    darkSum += v2;
    if (checkEmergencyStop()) return;
  }
  darkBaselineV = darkSum / 5.0f;
  float triggerLevel = darkBaselineV + signalThresholdV;

  setLed(true);
  delay(LED_SETTLE_MS);
  if (checkEmergencyStop()) return;

  if (!startMoveTo(minSafeStep)) return;
  if (!waitForMove()) return;
  delay(TURNAROUND_PAUSE_MS);
  if (checkEmergencyStop()) return;

  bool    found    = false;
  int32_t firstHit = 0;
  int32_t lastHit  = 0;
  float   peakV    = 0.0f;
  int32_t peakStep = 0;

  if (!startMoveTo(maxSafeStep)) return;
  while (true) {
    bool movingBefore = isMotorMoving();
    int32_t s0 = currentStep;
    float v1 = 0.0f, v2 = 0.0f;
    readAveraged20ms(v1, v2);
    int32_t s1 = currentStep;
    int32_t sMid = (s0 + s1) / 2;

    if (v2 > peakV) {
      peakV = v2;
      peakStep = sMid;
    }
    if (v2 >= triggerLevel) {
      if (!found) {
        found = true;
        firstHit = sMid;
      }
      lastHit = sMid;
    }

    if (checkEmergencyStop()) return;
    if (!movingBefore && !isMotorMoving()) break;
  }
  reportLimitIfHit();

  if (!startMoveTo(0)) return;
  if (!waitForMove()) return;

  if (!found) {
    boundsValid = false;
    saveFlash(false);
    Serial.print("ERR,NO_SIGNAL,dark_V=");
    Serial.print(darkBaselineV, 4);
    Serial.print(",trigger_V=");
    Serial.print(triggerLevel, 4);
    Serial.print(",peak_V=");
    Serial.println(peakV, 4);
    return;
  }

  scanStartStep = clampStep(firstHit - BOUND_MARGIN_STEPS);
  scanEndStep   = clampStep(lastHit  + BOUND_MARGIN_STEPS);
  if (scanStartStep >= scanEndStep) {
    scanEndStep = clampStep(scanStartStep + 4);
  }
  boundsValid = true;
  saveFlash(false);  // Persist bounds; send PARK before power-off

  Serial.print("OK,BOUNDS,start=");
  Serial.print(scanStartStep);
  Serial.print(",end=");
  Serial.print(scanEndStep);
  Serial.print(",dark_V=");
  Serial.print(darkBaselineV, 4);
  Serial.print(",peak_V=");
  Serial.print(peakV, 4);
  Serial.print(",peak_step=");
  Serial.println(peakStep);
}

void runScan(int passes) {
  if (!positionTrusted) {
    Serial.println("ERR,LOCKED,JOG to neutral and send ZERO before SCAN");
    return;
  }
  if (!boundsValid) {
    Serial.println("ERR,NO_BOUNDS,Run FIND_BOUNDS first");
    return;
  }
  if (passes < 1) passes = 1;
  if (passes > 50) passes = 50;

  int32_t preloadStep = clampStep(scanStartStep - BACKLASH_STEPS);

  for (int p = 1; p <= passes; p++) {
    // 1. Rewind past scanStart to take up 28BYJ-48 gearbox backlash
    if (!startMoveTo(preloadStep)) return;
    if (!waitForMove()) return;
    delay(TURNAROUND_PAUSE_MS);
    if (checkEmergencyStop()) return;

    // 2. Approach scanStart strictly in the forward direction
    if (preloadStep < scanStartStep) {
      if (!startMoveTo(scanStartStep)) return;
      if (!waitForMove()) return;
      delay(20);
      if (checkEmergencyStop()) return;
    }

    // 3. Framed step-and-measure forward scan (1 stationary reading per half-step)
    Serial.print("SCAN_START,");
    Serial.print(p);
    Serial.print(",");
    Serial.print(scanStartStep);
    Serial.print(",");
    Serial.print(scanEndStep);
    Serial.print(",");
    Serial.print(ledState ? 1 : 0);
    Serial.print(",");
    Serial.println(darkBaselineV, 4);

    for (int32_t s = scanStartStep; s <= scanEndStep; s++) {
      if (currentStep != s) {
        if (!startMoveTo(s)) return;
        if (!waitForMove()) return;
      }
      delay(STEP_SETTLE_MS);
      if (checkEmergencyStop()) return;

      float v1 = 0.0f, v2 = 0.0f;
      readAveraged20ms(v1, v2);

      Serial.print("DATA,");
      Serial.print(s);
      Serial.print(",");
      Serial.print(stepToDeg(s), 2);
      Serial.print(",");
      Serial.print(v1, 4);
      Serial.print(",");
      Serial.println(v2, 4);

      if (checkEmergencyStop()) return;
    }
    reportLimitIfHit();

    Serial.print("SCAN_END,");
    Serial.println(p);
  }

  // Return flexure to neutral 0 so plastic is not left under stress
  if (!startMoveTo(0)) return;
  if (!waitForMove()) return;
  Serial.println("OK,SCAN_COMPLETE,returned_to=0");
}

void processCommand(char *line) {
  while (*line == ' ' || *line == '\t') line++;
  if (*line == '\0') return;

  if (strcasecmp(line, "STOP") == 0) {
    requestAbort();
    Serial.println("OK,STOPPED");
  } else if (strcasecmp(line, "HELP") == 0) {
    printHelp();
  } else if (strcasecmp(line, "STATUS") == 0) {
    printStatus();
  } else if (strcasecmp(line, "ZERO") == 0) {
    requestZero();
  } else if (strcasecmp(line, "PARK") == 0) {
    runPark();
  } else if (strcasecmp(line, "SET_MIN") == 0) {
    if (!positionTrusted) {
      Serial.println("ERR,LOCKED,Send ZERO at neutral first");
    } else if (currentStep >= 0) {
      Serial.println("ERR,SET_MIN,Current step must be negative");
    } else {
      minSafeStep = currentStep;
      if (boundsValid && scanStartStep < minSafeStep) boundsValid = false;
      memBarrier();
      saveFlash(false);
      Serial.print("OK,SET_MIN,min_safe=");
      Serial.print(minSafeStep);
      Serial.print(",deg=");
      Serial.println(stepToDeg(minSafeStep), 2);
    }
  } else if (strcasecmp(line, "SET_MAX") == 0) {
    if (!positionTrusted) {
      Serial.println("ERR,LOCKED,Send ZERO at neutral first");
    } else if (currentStep <= 0) {
      Serial.println("ERR,SET_MAX,Current step must be positive");
    } else {
      maxSafeStep = currentStep;
      if (boundsValid && scanEndStep > maxSafeStep) boundsValid = false;
      memBarrier();
      saveFlash(false);
      Serial.print("OK,SET_MAX,max_safe=");
      Serial.print(maxSafeStep);
      Serial.print(",deg=");
      Serial.println(stepToDeg(maxSafeStep), 2);
    }
  } else if (strncasecmp(line, "LIMITS ", 7) == 0) {
    float deg = (float)atof(line + 7);
    if (deg < 2.0f || deg > ABS_CEILING_DEG) {
      Serial.print("ERR,LIMITS_RANGE,Use 2.0 to ");
      Serial.println(ABS_CEILING_DEG, 1);
    } else {
      int32_t steps = (int32_t)((deg / 360.0f) * STEPS_PER_REV + 0.5f);
      minSafeStep = -steps;
      maxSafeStep =  steps;
      if (boundsValid && (scanStartStep < minSafeStep || scanEndStep > maxSafeStep)) {
        boundsValid = false;
      }
      memBarrier();
      bool stayParked = positionTrusted && flashParkedFlag && (currentStep == 0);
      saveFlash(stayParked);
      Serial.print("OK,LIMITS,min_safe=");
      Serial.print(minSafeStep);
      Serial.print(",max_safe=");
      Serial.print(maxSafeStep);
      Serial.print(",deg=+/-");
      Serial.println(deg, 1);
    }
  } else if (strcasecmp(line, "FACTORY_RESET") == 0) {
    if (isMotorMoving()) {
      Serial.println("ERR,BUSY,Stop motor first");
    } else {
      minSafeStep      = -DEFAULT_SAFE_STEPS;
      maxSafeStep      =  DEFAULT_SAFE_STEPS;
      boundsValid      = false;
      scanStartStep    = 0;
      scanEndStep      = 0;
      signalThresholdV = 0.15f;
      positionTrusted  = false;
      memBarrier();
      saveFlash(false);
      Serial.println("OK,FACTORY_RESET,Locked until ZERO");
    }
  } else if (strncasecmp(line, "JOG ", 4) == 0) {
    int32_t delta = (int32_t)atol(line + 4);
    bool recovery = !positionTrusted;
    if (recovery && (delta > MAX_RECOVERY_JOG_STEPS || delta < -MAX_RECOVERY_JOG_STEPS)) {
      Serial.print("WARN,LOCKED_JOG_CAPPED,max=");
      Serial.println(MAX_RECOVERY_JOG_STEPS);
    }
    if (startMoveTo(currentStep + delta, recovery) && waitForMove()) {
      Serial.print("OK,JOG,step=");
      Serial.print(currentStep);
      Serial.print(",deg=");
      Serial.println(stepToDeg(currentStep), 2);
    }
  } else if (strncasecmp(line, "GOTO ", 5) == 0) {
    int32_t target = (int32_t)atol(line + 5);
    if (startMoveTo(target, false) && waitForMove()) {
      Serial.print("OK,GOTO,step=");
      Serial.print(currentStep);
      Serial.print(",deg=");
      Serial.println(stepToDeg(currentStep), 2);
    }
  } else if (strncasecmp(line, "LED ", 4) == 0) {
    int val = atoi(line + 4);
    setLed(val != 0);
    Serial.print("OK,LED,");
    Serial.println(ledState ? 1 : 0);
  } else if (strncasecmp(line, "THRESH ", 7) == 0) {
    float val = (float)atof(line + 7);
    if (val > 0.005f && val < 3.0f) {
      signalThresholdV = val;
      bool stayParked = positionTrusted && flashParkedFlag && (currentStep == 0);
      saveFlash(stayParked);
      Serial.print("OK,THRESH,");
      Serial.println(signalThresholdV, 4);
    } else {
      Serial.println("ERR,THRESH_RANGE,Use 0.01 to 2.99 V");
    }
  } else if (strcasecmp(line, "FIND_BOUNDS") == 0) {
    runFindBounds();
  } else if (strcasecmp(line, "SCAN") == 0) {
    runScan(1);
  } else if (strncasecmp(line, "SCAN ", 5) == 0) {
    int n = atoi(line + 5);
    runScan(n);
  } else {
    Serial.print("ERR,UNKNOWN_CMD,");
    Serial.println(line);
  }
}

// ==================== CORE 0: SETUP & LOOP ====================
void setup() {
  Serial.begin(115200);

  // Comment out these two lines if using a Pico 2 W
  pinMode(PIN_SMPS_PWM, OUTPUT);
  digitalWrite(PIN_SMPS_PWM, HIGH);

  pinMode(LED_CTRL_PIN, OUTPUT);
  digitalWrite(LED_CTRL_PIN, LOW);

  analogReadResolution(12);

  EEPROM.begin(256);
  loadFlash();

  uint32_t t0 = millis();
  while (!Serial && (uint32_t)(millis() - t0) < 2000UL) {
    delay(10);
  }

  if (positionTrusted) {
    Serial.print("READY,UNLOCKED,parked=1,min_safe=");
    Serial.print(minSafeStep);
    Serial.print(",max_safe=");
    Serial.print(maxSafeStep);
    Serial.print(",bounds_valid=");
    Serial.println(boundsValid ? 1 : 0);
  } else {
    Serial.print("READY,LOCKED,min_safe=");
    Serial.print(minSafeStep);
    Serial.print(",max_safe=");
    Serial.println(maxSafeStep);
    Serial.println("WARN,Not parked cleanly. Carefully JOG to neutral and send ZERO.");
  }
}

void loop() {
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '!') {
      rxLen = 0;
      requestAbort();
      Serial.println("OK,STOPPED");
      return;
    }
    if (c == '\r' || c == '\n') {
      if (rxLen > 0) {
        rxBuf[rxLen] = '\0';
        rxLen = 0;
        processCommand(rxBuf);
      }
    } else if (rxLen < sizeof(rxBuf) - 1) {
      rxBuf[rxLen++] = c;
    }
  }
}

// ==================== CORE 1: HARD-LIMITED MOTION ENGINE ====================
int32_t  stepPos          = 0;
bool     moveActive       = false;
bool     moveEnforceLimit = true;
int32_t  moveTarget       = 0;
int32_t  moveDir          = 1;
int32_t  moveTotalSteps   = 0;
int32_t  moveStepsDone    = 0;
uint32_t lastStepUs       = 0;

void setup1() {
  pinMode(PIN_MS, OUTPUT);
  digitalWrite(PIN_MS, LOW);  // MS1=HIGH (MS2 & MS3 unconnected/LOW) -> Half-step

  pinMode(PIN_STEP, OUTPUT);
  pinMode(PIN_DIR, OUTPUT);
  digitalWrite(PIN_STEP, LOW);
  digitalWrite(PIN_DIR, HIGH);
}

void loop1() {
  memBarrier();

  if (cmdAbort) {
    moveActive = false;
    motorBusy  = false;
    cmdGo      = false;
    cmdAbort   = false;
    memBarrier();
    return;
  }

  if (cmdZero && !moveActive) {
    stepPos     = 0;
    currentStep = 0;
    cmdZero     = false;
    memBarrier();
    return;
  }

  if (cmdGo) {
    bool enforce      = cmdEnforceLimits;
    int32_t requested = cmdTargetStep;
    int32_t target    = requested;

    if (enforce) {
      target = clampStep(requested);
      if (target != requested) {
        limitHitFlag = true;
      }
    }

    int32_t delta = target - stepPos;
    if (!enforce) {
      if (delta >  MAX_RECOVERY_JOG_STEPS) delta =  MAX_RECOVERY_JOG_STEPS;
      if (delta < -MAX_RECOVERY_JOG_STEPS) delta = -MAX_RECOVERY_JOG_STEPS;
      target = stepPos + delta;
    }

    if (delta == 0) {
      moveActive = false;
      motorBusy  = false;
    } else {
      moveEnforceLimit = enforce;
      moveTarget       = target;
      moveDir          = (delta > 0) ? 1 : -1;
      moveTotalSteps   = (delta > 0) ? delta : -delta;
      moveStepsDone    = 0;
      moveActive       = true;
      motorBusy        = true;

      digitalWrite(PIN_DIR, (moveDir > 0) ? HIGH : LOW);
      delayMicroseconds(5);
      lastStepUs = micros();
    }

    cmdGo = false;
    memBarrier();
  }

  if (!moveActive) return;

  int32_t remaining = moveTotalSteps - moveStepsDone;
  int32_t edgeDist  = (moveStepsDone < remaining) ? moveStepsDone : remaining;

  uint32_t intervalUs = CRUISE_INTERVAL_US;
  if (START_INTERVAL_US > CRUISE_INTERVAL_US && edgeDist < RAMP_STEPS) {
    intervalUs = START_INTERVAL_US
      - ((START_INTERVAL_US - CRUISE_INTERVAL_US) * (uint32_t)edgeDist) / (uint32_t)RAMP_STEPS;
  }

  uint32_t now = micros();
  if ((uint32_t)(now - lastStepUs) >= intervalUs) {
    lastStepUs = now;

    int32_t nextPos = stepPos + moveDir;
    if (moveEnforceLimit && (nextPos > maxSafeStep || nextPos < minSafeStep)) {
      limitHitFlag = true;
      moveActive   = false;
      motorBusy    = false;
      memBarrier();
      return;
    }

    digitalWrite(PIN_STEP, HIGH);
    delayMicroseconds(10);
    digitalWrite(PIN_STEP, LOW);

    stepPos     = nextPos;
    currentStep = stepPos;
    moveStepsDone++;

    if (stepPos == moveTarget) {
      moveActive = false;
      motorBusy  = false;
    }
    memBarrier();
  }
}