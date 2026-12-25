/*
 * uno_l293d_omni.ino
 * ------------------
 * Autonomous Robot Motion Controller:
 *   ESP32-S3 (GPIO 41 TX -> Uno A2 SoftwareSerial RX @ 38400) or USB Serial @ 115200
 *   <-> Arduino Uno R3
 *   <-> L293D 4-Channel Motor Shield V1 (4x TT motors + Omni/Mecanum wheels)
 *   <-> MPU6050 IMU (Hardware I2C: A4=SDA, A5=SCL)
 *   <-> Front HC-SR04 Ultrasonic Sensor (A0=TRIG, A1=ECHO; or D9/D10)
 *
 * ZERO external libraries required! Uses only built-in <Arduino.h>, <Wire.h>, <SoftwareSerial.h>.
 *
 * L293D Shield V1 Pinout (74HC595 shift register):
 *   Shift Register: LATCH=12, CLK=4, ENABLE=7, DATA=8
 *   PWM Pins:       M1=11, M2=3, M3=6, M4=5
 *   74HC595 Bits:   Q0=M4A, Q1=M2A, Q2=M1A, Q3=M1B, Q4=M2B, Q5=M3A, Q6=M4B, Q7=M3B
 *
 * MUHIM ULANISH QOIDALARI (Power & Wiring):
 *   1. L293D Shield dagi sariq "PWR" jumperini OLIB TASHLANG!
 *      - EXT_PWR klemalariga 7.4V (2S Li-Ion) motor batareyasini ulang.
 *      - ESP32-S3 va Uno ga alohida 5V stabilizator (UBEC/powerbank) bering.
 *      - ESP32-S3 GND <-> Uno GND umumiy bo'lishi shart!
 *   2. ESP32-S3 <-> Uno (SoftwareSerial @ 38400):
 *      - ESP32-S3 GPIO 41 (TX, 3.3V) -> Uno A2 (RX) (to'g'ridan-to'g'ri)
 *      - Uno A3 (TX, 5V) -> 1k/2k kuchlanish bo'luvchi -> ESP32-S3 RX (ixtiyoriy)
 *      - Uno D0/D1 (USB) kod yuklash va Serial Monitor (115200) uchun bo'sh qoladi!
 *   3. Motor ulanishi:
 *      M1 = Old-Chap (FL), M2 = Old-O'ng (FR), M3 = Orqa-Chap (RL), M4 = Orqa-O'ng (RR)
 *   4. MPU6050 (GY-521): VCC->5V, GND->GND, SDA->A4, SCL->A5
 *   5. HC-SR04: VCC->5V, GND->GND, TRIG->A0, ECHO->A1
 *      (Muqobil variant: L293D Servo headerlaridagi D9/D10 pinlari)
 *
 * Serial protocol (USB Serial @ 115200, ESP32-S3 SoftwareSerial A2/A3 @ 38400):
 *   "V,<vx>,<vy>,<wz>\n"       (m/s, m/s, rad/s)
 *   "T,<t1>,<t2>,<t3>,<t4>\n"  (per-motor trim 0.50..1.20)
 *   "STOP\n"
 *   "PING\n"                  -> "PONG"
 *   "INFO\n"                  -> full status
 *   "ZERO\n"                  -> reset yaw = 0 ("ZERO_OK")
 *   "CAL\n"                   -> recalibrate gyro Z ("CAL_OK" / "CAL_NO_IMU")
 *   "H,<0|1>\n"               -> toggle MPU6050 heading hold ("HOLD_ON" / "HOLD_OFF")
 *   "U,<0|1>\n"               -> toggle ultrasonic front brake ("US_ON" / "US_OFF")
 *   "S,<stop_cm>,<slow_cm>\n" -> tune ultrasonic thresholds ("US_CFG_OK")
 *   "M,<1..4>,<-255..255>\n"  -> single-motor test for 1 s ("MOTOR_TEST_OK")
 *   "TEL,<0|1>\n"             -> toggle 4 Hz telemetry ("TEL_ON" / "TEL_OFF")
 */

#include <Arduino.h>
#include <Wire.h>
#include <SoftwareSerial.h>

// ESP32-S3 link via SoftwareSerial (keeps USB D0/D1 free for flashing & monitor)
#define ESP_RX_PIN      A2
#define ESP_TX_PIN      A3
#define ESP_BAUD        38400
SoftwareSerial EspSerial(ESP_RX_PIN, ESP_TX_PIN);

// Kinematics mode:
//   0 = MODE_SKID_4WD   (parallel 4-wheel skid: vy ignored)
//   1 = MODE_HOLONOMIC  (45-deg X-omni / Mecanum inverse kinematics: uses vx, vy, wz)
#define MODE_SKID_4WD   0
#define MODE_HOLONOMIC  1
#define KINEMATICS_MODE MODE_SKID_4WD   // Parallel Omni (M1,M3 left; M2,M4 right)

// Flip sign (+1 or -1) if any TT motor spins backward
#define INV_M1  1
#define INV_M2  1
#define INV_M3  1
#define INV_M4  1

// Per-motor calibration trim (tune 0.50..1.20 so robot drives dead-straight)
#define TRIM_M1 1.00f
#define TRIM_M2 1.00f
#define TRIM_M3 1.00f
#define TRIM_M4 1.00f

// MPU6050 configuration (Hardware I2C: SDA=A4, SCL=A5)
#define IMU_Z_SIGN        1     // Set to -1 if MPU6050 is mounted upside down
#define YAW_HOLD_DEFAULT  true

static const uint8_t MPU_ADDR_LOW    = 0x68;
static const uint8_t MPU_ADDR_HIGH   = 0x69;
static const uint8_t REG_CONFIG      = 0x1A;
static const uint8_t REG_GYRO_CONFIG = 0x1B;
static const uint8_t REG_GYRO_ZOUT_H = 0x47;
static const uint8_t REG_PWR_MGMT_1  = 0x6B;
static const uint8_t REG_WHO_AM_I    = 0x75;
static const float   GYRO_LSB_500DPS = 65.5f;   // +/-500 deg/s full scale
static const float   GYRO_DEADBAND   = 0.35f;   // deg/s noise floor
static const unsigned long IMU_MS    = 10;      // 100 Hz IMU update

// Front HC-SR04 Ultrasonic configuration
#define US_TRIG_PIN       A0
#define US_ECHO_PIN       A1
// Alternative (L293D SERVO headers): #define US_TRIG_PIN 9 / #define US_ECHO_PIN 10

#define US_STOP_CM        18.0f
#define US_SLOW_CM        35.0f
#define US_MAX_CM         200.0f
#define US_PING_MS        60
#define US_TIMEOUT_US     12000UL
#define US_GUARD_DEFAULT  true

// Closed-loop yaw / steering gains
static const float KP_YAW           = 2.80f;   // rad/s per rad heading error
static const float KD_YAW           = 0.18f;   // damping on gyro rate
static const float KP_RATE          = 0.25f;   // gentle gyro-rate assist when turning

// Velocity & safety tuning (matched to L293D + yellow TT gearmotors)
static const float MAX_LINEAR_MPS   = 0.40f;
static const float MAX_ANGULAR_RADS = 1.50f;
static const uint8_t RAMP_STEP      = 26;      // Snappier start/stop/turn per 20 ms tick
static const unsigned long CTRL_MS  = 20;      // 50 Hz control + ramp loop
static const unsigned long WATCHDOG_MS = 500;
static const unsigned long TEL_MS   = 250;     // 4 Hz status telemetry
static const unsigned long MOTOR_TEST_MS = 1000;

uint8_t minPwm = 125;                          // Overcomes TT + L293D deadzone (live P,<60..190>)
uint8_t kinMode = KINEMATICS_MODE;             // Live toggle K,<0|1>

// L293D Motor Shield V1 pins
static const uint8_t PIN_LATCH  = 12;
static const uint8_t PIN_CLK    = 4;
static const uint8_t PIN_ENABLE = 7;
static const uint8_t PIN_DATA   = 8;

static const uint8_t PWM_PINS[4] = {11, 3, 6, 5};  // M1, M2, M3, M4
static const uint8_t BIT_A[4]    = {2, 1, 5, 0};   // M1A=Q2, M2A=Q1, M3A=Q5, M4A=Q0
static const uint8_t BIT_B[4]    = {3, 4, 7, 6};   // M1B=Q3, M2B=Q4, M3B=Q7, M4B=Q6
static const int8_t  INV_DIR[4]  = {INV_M1, INV_M2, INV_M3, INV_M4};

// Motor state
uint8_t latchState = 0;
int16_t targetPwm[4]  = {0, 0, 0, 0};
int16_t currentPwm[4] = {0, 0, 0, 0};
float   motorTrim[4]  = {TRIM_M1, TRIM_M2, TRIM_M3, TRIM_M4};

// Command & control state
float cmdVx = 0.0f, cmdVy = 0.0f, cmdWz = 0.0f;
unsigned long lastCmdMs  = 0;
unsigned long lastCtrlMs = 0;
unsigned long lastTelMs  = 0;
bool telEnabled = true;

// Single-motor test state
bool testMotorActive = false;
uint8_t testMotorIdx = 0;
int16_t testMotorPwm = 0;
unsigned long testMotorEndMs = 0;

// MPU6050 state
uint8_t mpuAddr = 0;
bool  imuOk = false;
bool  yawHoldEnabled = YAW_HOLD_DEFAULT;
bool  headingLocked = false;
float gyroZBias = 0.0f;
float gyroZ_dps = 0.0f;
float gyroZ_rads = 0.0f;
float yawDeg = 0.0f;
float targetYawDeg = 0.0f;
unsigned long lastImuMs = 0;
unsigned long lastImuUs = 0;

// Ultrasonic state
bool  usGuardEnabled = US_GUARD_DEFAULT;
bool  usBlocked = false;
float usStopCm = US_STOP_CM;
float usSlowCm = US_SLOW_CM;
float usHist[3] = {US_MAX_CM, US_MAX_CM, US_MAX_CM};
uint8_t usHistIdx = 0;
float usDistCm = US_MAX_CM;
unsigned long lastUsMs = 0;

// Serial line buffers (USB + ESP32-S3 SoftwareSerial)
char rxBuf[64];
uint8_t rxLen = 0;
char espRxBuf[48];
uint8_t espRxLen = 0;

static float wrapAngleDeg(float a) {
  while (a > 180.0f)  a -= 360.0f;
  while (a < -180.0f) a += 360.0f;
  return a;
}

static float median3(float a, float b, float c) {
  if (a > b) { float t = a; a = b; b = t; }
  if (b > c) { float t = b; b = c; c = t; }
  if (a > b) { float t = a; a = b; b = t; }
  return b;
}

void updateShiftRegister() {
  digitalWrite(PIN_LATCH, LOW);
  shiftOut(PIN_DATA, PIN_CLK, MSBFIRST, latchState);
  digitalWrite(PIN_LATCH, HIGH);
}

void setMotorRaw(uint8_t idx, int16_t cmd) {
  int16_t val = cmd * INV_DIR[idx];
  if (val == 0) {
    latchState &= ~((1 << BIT_A[idx]) | (1 << BIT_B[idx]));
    analogWrite(PWM_PINS[idx], 0);
    return;
  }

  bool forward = (val > 0);
  uint16_t mag = (uint16_t)(forward ? val : -val);
  if (mag > 255) mag = 255;

  uint8_t pwm = (uint8_t)map((long)mag, 1, 255, minPwm, 255);
  if (forward) {
    latchState |= (1 << BIT_A[idx]);
    latchState &= ~(1 << BIT_B[idx]);
  } else {
    latchState &= ~(1 << BIT_A[idx]);
    latchState |= (1 << BIT_B[idx]);
  }
  analogWrite(PWM_PINS[idx], pwm);
}

void stopAllMotors() {
  latchState = 0;
  updateShiftRegister();
  for (uint8_t i = 0; i < 4; i++) {
    targetPwm[i] = 0;
    currentPwm[i] = 0;
    analogWrite(PWM_PINS[i], 0);
  }
}

void stepMotorRamp() {
  bool changed = false;
  for (uint8_t i = 0; i < 4; i++) {
    int16_t diff = targetPwm[i] - currentPwm[i];
    if (diff == 0) continue;
    if (diff > RAMP_STEP)       currentPwm[i] += RAMP_STEP;
    else if (diff < -RAMP_STEP) currentPwm[i] -= RAMP_STEP;
    else                        currentPwm[i] = targetPwm[i];
    setMotorRaw(i, currentPwm[i]);
    changed = true;
  }
  if (changed) {
    updateShiftRegister();
  }
}

void applyTwist(float vx, float vy, float wz) {
  float nx = constrain(vx / MAX_LINEAR_MPS, -1.0f, 1.0f);
  float ny = constrain(vy / MAX_LINEAR_MPS, -1.0f, 1.0f);
  float nw = constrain(wz / MAX_ANGULAR_RADS, -1.0f, 1.0f);

  float m[4];
  if (kinMode == MODE_HOLONOMIC) {
    // 45-deg X-omni / mecanum mix (FL, FR, RL, RR)
    m[0] = nx - ny - nw;
    m[1] = nx + ny + nw;
    m[2] = nx + ny - nw;
    m[3] = nx - ny + nw;
  } else {
    // Parallel Omni / 4WD skid-steer mix (M1,M3 left; M2,M4 right)
    m[0] = nx - nw;
    m[1] = nx + nw;
    m[2] = nx - nw;
    m[3] = nx + nw;
  }

  float maxMag = 1.0f;
  for (uint8_t i = 0; i < 4; i++) {
    float a = fabs(m[i]);
    if (a > maxMag) maxMag = a;
  }

  for (uint8_t i = 0; i < 4; i++) {
    float norm = (m[i] / maxMag) * motorTrim[i];
    norm = constrain(norm, -1.0f, 1.0f);
    targetPwm[i] = (fabs(norm) < 0.03f) ? 0 : (int16_t)round(norm * 255.0f);
  }
}

// --- Built-in MPU6050 I2C Driver ---
static bool i2cWriteByte(uint8_t addr, uint8_t reg, uint8_t val) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(val);
  return (Wire.endTransmission(true) == 0);
}

static bool i2cReadGyroZRaw(int16_t &outRaw) {
  Wire.beginTransmission(mpuAddr);
  Wire.write(REG_GYRO_ZOUT_H);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint8_t)mpuAddr, (uint8_t)2, (uint8_t)true) != 2) return false;
#ifdef WIRE_HAS_TIMEOUT
  if (Wire.getWireTimeoutFlag()) {
    Wire.clearWireTimeoutFlag();
    return false;
  }
#endif
  uint8_t hi = Wire.read();
  uint8_t lo = Wire.read();
  outRaw = (int16_t)(((uint16_t)hi << 8) | lo);
  return true;
}

static bool probeMpuAddr(uint8_t addr) {
  Wire.beginTransmission(addr);
  Wire.write(REG_WHO_AM_I);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint8_t)addr, (uint8_t)1, (uint8_t)true) != 1) return false;
#ifdef WIRE_HAS_TIMEOUT
  if (Wire.getWireTimeoutFlag()) {
    Wire.clearWireTimeoutFlag();
    return false;
  }
#endif
  uint8_t who = Wire.read();
  return (who != 0x00 && who != 0xFF);
}

bool calibrateGyroZ() {
  if (!imuOk) return false;
  long sum = 0;
  uint16_t okCount = 0;
  for (uint16_t i = 0; i < 300; i++) {
    int16_t raw = 0;
    if (i2cReadGyroZRaw(raw)) {
      sum += raw;
      okCount++;
    }
    delay(2);
  }
  if (okCount < 100) return false;
  gyroZBias = (float)sum / (float)okCount;
  yawDeg = 0.0f;
  targetYawDeg = 0.0f;
  headingLocked = false;
  gyroZ_dps = 0.0f;
  gyroZ_rads = 0.0f;
  lastImuUs = micros();
  lastImuMs = millis();
  return true;
}

void initImu() {
  Wire.begin();
  Wire.setClock(400000);
#ifdef WIRE_HAS_TIMEOUT
  Wire.setWireTimeout(3000, true);
#endif
  delay(20);

  if (probeMpuAddr(MPU_ADDR_LOW))       mpuAddr = MPU_ADDR_LOW;
  else if (probeMpuAddr(MPU_ADDR_HIGH)) mpuAddr = MPU_ADDR_HIGH;
  else {
    imuOk = false;
    return;
  }

  bool ok = i2cWriteByte(mpuAddr, REG_PWR_MGMT_1, 0x01) &&  // Wake, PLL X-gyro clock
            i2cWriteByte(mpuAddr, REG_CONFIG, 0x03) &&      // 44 Hz DLPF
            i2cWriteByte(mpuAddr, REG_GYRO_CONFIG, 0x08);   // +/-500 deg/s
  delay(50);

  if (!ok) {
    imuOk = false;
    return;
  }

  imuOk = true;
  if (!calibrateGyroZ()) {
    imuOk = false;
  }
}

void updateImu() {
  if (!imuOk) return;
  unsigned long nowMs = millis();
  if (nowMs - lastImuMs < IMU_MS) return;
  lastImuMs = nowMs;

  unsigned long nowUs = micros();
  float dt = (float)(nowUs - lastImuUs) * 1e-6f;
  lastImuUs = nowUs;
  if (dt < 0.001f || dt > 0.1f) dt = 0.01f;

  int16_t raw = 0;
  if (!i2cReadGyroZRaw(raw)) {
#ifdef WIRE_HAS_TIMEOUT
    if (Wire.getWireTimeoutFlag()) Wire.clearWireTimeoutFlag();
#endif
    return;
  }

  float dps = (((float)raw - gyroZBias) / GYRO_LSB_500DPS) * (float)IMU_Z_SIGN;
  if (fabs(dps) < GYRO_DEADBAND) dps = 0.0f;

  gyroZ_dps = dps;
  gyroZ_rads = dps * (PI / 180.0f);
  yawDeg = wrapAngleDeg(yawDeg + dps * dt);
}

// --- Front HC-SR04 Ultrasonic Driver (3-sample median filter) ---
void initUltrasonic() {
  pinMode(US_TRIG_PIN, OUTPUT);
  pinMode(US_ECHO_PIN, INPUT);
  digitalWrite(US_TRIG_PIN, LOW);
}

void updateUltrasonic() {
  unsigned long nowMs = millis();
  if (nowMs - lastUsMs < US_PING_MS) return;
  lastUsMs = nowMs;

  digitalWrite(US_TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(US_TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(US_TRIG_PIN, LOW);

  unsigned long dur = pulseIn(US_ECHO_PIN, HIGH, US_TIMEOUT_US);
  float cm = (dur == 0) ? US_MAX_CM : constrain((float)dur * 0.01715f, 2.0f, US_MAX_CM);

  usHist[usHistIdx] = cm;
  usHistIdx = (usHistIdx + 1) % 3;
  usDistCm = median3(usHist[0], usHist[1], usHist[2]);
}

// --- Integrated 50 Hz Motion Control Loop ---
void updateControl() {
  unsigned long nowMs = millis();
  if (nowMs - lastCtrlMs < CTRL_MS) return;
  lastCtrlMs = nowMs;

  // Single-motor bench test mode
  if (testMotorActive) {
    if ((long)(nowMs - testMotorEndMs) >= 0) {
      testMotorActive = false;
      stopAllMotors();
    } else {
      latchState = 0;
      for (uint8_t i = 0; i < 4; i++) {
        analogWrite(PWM_PINS[i], 0);
      }
      setMotorRaw(testMotorIdx, testMotorPwm);
      updateShiftRegister();
    }
    return;
  }

  // Serial command watchdog
  if (nowMs - lastCmdMs > WATCHDOG_MS) {
    cmdVx = 0.0f;
    cmdVy = 0.0f;
    cmdWz = 0.0f;
    headingLocked = false;
    usBlocked = false;
    stopAllMotors();
    lastCmdMs = nowMs;
    return;
  }

  float effVx = cmdVx;
  float effVy = cmdVy;
  float effWz = cmdWz;

  // 1) Ultrasonic 2-stage front collision guard (only limits forward motion)
  if (usGuardEnabled && effVx > 0.0f) {
    if (usDistCm <= usStopCm) {
      effVx = 0.0f;
      usBlocked = true;
    } else if (usDistCm < usSlowCm) {
      float span = max(1.0f, usSlowCm - usStopCm);
      effVx *= (usDistCm - usStopCm) / span;
      usBlocked = false;
    } else {
      usBlocked = false;
    }
  } else {
    usBlocked = (usGuardEnabled && usDistCm <= usStopCm);
  }

  // 2) MPU6050 straight-line heading hold & yaw-rate damping
  if (imuOk && yawHoldEnabled) {
    bool moving = (fabs(effVx) > 0.02f || fabs(effVy) > 0.02f);
    bool turning = (fabs(effWz) >= 0.05f);

    if (moving && !turning) {
      if (!headingLocked) {
        targetYawDeg = yawDeg;
        headingLocked = true;
      }
      float yawErrRad = wrapAngleDeg(targetYawDeg - yawDeg) * (PI / 180.0f);
      effWz = constrain(KP_YAW * yawErrRad - KD_YAW * gyroZ_rads, -1.0f, 1.0f);
    } else if (turning) {
      headingLocked = false;
      targetYawDeg = yawDeg;
      effWz = constrain(effWz + KP_RATE * (effWz - gyroZ_rads), -MAX_ANGULAR_RADS, MAX_ANGULAR_RADS);
    } else {
      headingLocked = false;
      targetYawDeg = yawDeg;
    }
  }

  applyTwist(effVx, effVy, effWz);
  stepMotorRamp();
}

void printTelemetry() {
  Serial.print(F("STAT,US="));
  Serial.print(usDistCm, 1);
  Serial.print(F(",BLK="));
  Serial.print(usBlocked ? 1 : 0);
  Serial.print(F(",IMU="));
  Serial.print(imuOk ? 1 : 0);
  Serial.print(F(",YAW="));
  Serial.print(yawDeg, 1);
  Serial.print(F(",GZ="));
  Serial.print(gyroZ_dps, 1);
  Serial.print(F(",HOLD="));
  Serial.println(yawHoldEnabled ? 1 : 0);
}

void printInfo(Stream &out) {
  out.print(F("INFO,IMU="));
  out.print(imuOk ? 1 : 0);
  out.print(F(",ADDR=0x"));
  out.print(mpuAddr, HEX);
  out.print(F(",HOLD="));
  out.print(yawHoldEnabled ? 1 : 0);
  out.print(F(",US_GUARD="));
  out.print(usGuardEnabled ? 1 : 0);
  out.print(F(",STOP_CM="));
  out.print(usStopCm, 0);
  out.print(F(",SLOW_CM="));
  out.print(usSlowCm, 0);
  out.print(F(",US_CM="));
  out.print(usDistCm, 1);
  out.print(F(",YAW="));
  out.println(yawDeg, 1);
}

void processLine(char *line, Stream &out) {
  if (strcmp(line, "PING") == 0) {
    out.println(F("PONG"));
    return;
  }
  if (strcmp(line, "INFO") == 0) {
    printInfo(out);
    return;
  }
  if (strcmp(line, "STOP") == 0) {
    cmdVx = 0.0f;
    cmdVy = 0.0f;
    cmdWz = 0.0f;
    testMotorActive = false;
    headingLocked = false;
    targetYawDeg = yawDeg;
    stopAllMotors();
    lastCmdMs = millis();
    return;
  }
  if (strcmp(line, "ZERO") == 0) {
    yawDeg = 0.0f;
    targetYawDeg = 0.0f;
    headingLocked = false;
    out.println(F("ZERO_OK"));
    return;
  }
  if (strcmp(line, "CAL") == 0) {
    cmdVx = 0.0f; cmdVy = 0.0f; cmdWz = 0.0f;
    testMotorActive = false;
    stopAllMotors();
    if (calibrateGyroZ()) out.println(F("CAL_OK"));
    else                  out.println(F("CAL_NO_IMU"));
    lastCmdMs = millis();
    return;
  }
  if (line[0] == 'H' && line[1] == ',') {
    yawHoldEnabled = (atoi(line + 2) != 0);
    headingLocked = false;
    out.println(yawHoldEnabled ? F("HOLD_ON") : F("HOLD_OFF"));
    return;
  }
  if (line[0] == 'P' && line[1] == ',') {
    minPwm = (uint8_t)constrain(atoi(line + 2), 60, 190);
    out.println(F("PWM_OK"));
    return;
  }
  if (line[0] == 'K' && line[1] == ',') {
    kinMode = (atoi(line + 2) != 0) ? MODE_HOLONOMIC : MODE_SKID_4WD;
    out.println(kinMode == MODE_HOLONOMIC ? F("KIN_HOLO") : F("KIN_SKID"));
    return;
  }
  if (line[0] == 'U' && line[1] == ',') {
    usGuardEnabled = (atoi(line + 2) != 0);
    if (!usGuardEnabled) usBlocked = false;
    out.println(usGuardEnabled ? F("US_ON") : F("US_OFF"));
    return;
  }
  if (line[0] == 'T' && line[1] == 'E' && line[2] == 'L' && line[3] == ',') {
    telEnabled = (atoi(line + 4) != 0);
    out.println(telEnabled ? F("TEL_ON") : F("TEL_OFF"));
    return;
  }
  if (line[0] == 'S' && line[1] == ',') {
    char *p1 = line + 2;
    char *p2 = strchr(p1, ',');
    if (!p2) return;
    *p2++ = '\0';
    float st = constrain((float)atof(p1), 5.0f, 100.0f);
    float sl = constrain((float)atof(p2), st + 5.0f, 180.0f);
    usStopCm = st;
    usSlowCm = sl;
    out.println(F("US_CFG_OK"));
    return;
  }
  if (line[0] == 'M' && line[1] == ',') {
    char *p1 = line + 2;
    char *p2 = strchr(p1, ',');
    if (!p2) return;
    *p2++ = '\0';
    int mIdx = atoi(p1);
    int pwm = constrain(atoi(p2), -255, 255);
    if (mIdx < 1 || mIdx > 4) return;
    cmdVx = 0.0f; cmdVy = 0.0f; cmdWz = 0.0f;
    testMotorIdx = (uint8_t)(mIdx - 1);
    testMotorPwm = (int16_t)pwm;
    testMotorActive = (pwm != 0);
    testMotorEndMs = millis() + MOTOR_TEST_MS;
    if (!testMotorActive) stopAllMotors();
    lastCmdMs = millis();
    out.println(F("MOTOR_TEST_OK"));
    return;
  }
  if (line[0] == 'T' && line[1] == ',') {
    char *p = line + 2;
    for (uint8_t i = 0; i < 4; i++) {
      char *comma = (i < 3) ? strchr(p, ',') : nullptr;
      if (i < 3 && !comma) return;
      if (comma) *comma++ = '\0';
      motorTrim[i] = constrain((float)atof(p), 0.50f, 1.20f);
      p = comma;
    }
    out.println(F("TRIM_OK"));
    return;
  }
  if (line[0] == 'V' && line[1] == ',') {
    char *p1 = line + 2;
    char *p2 = strchr(p1, ',');
    if (!p2) return;
    *p2++ = '\0';
    char *p3 = strchr(p2, ',');
    if (!p3) return;
    *p3++ = '\0';

    testMotorActive = false;
    cmdVx = (float)atof(p1);
    cmdVy = (float)atof(p2);
    cmdWz = (float)atof(p3);
    lastCmdMs = millis();
  }
}

void pollSerial(Stream &port, char *buf, uint8_t &len, uint8_t cap) {
  while (port.available() > 0) {
    char c = (char)port.read();
    if (c == '\r') continue;
    if (c == '\n') {
      buf[len] = '\0';
      if (len > 0) {
        processLine(buf, port);
      }
      len = 0;
    } else if (len < cap - 1) {
      buf[len++] = c;
    } else {
      len = 0;  // Reset on overflow
    }
  }
}

void setup() {
  pinMode(PIN_LATCH, OUTPUT);
  pinMode(PIN_CLK, OUTPUT);
  pinMode(PIN_ENABLE, OUTPUT);
  pinMode(PIN_DATA, OUTPUT);
  for (uint8_t i = 0; i < 4; i++) {
    pinMode(PWM_PINS[i], OUTPUT);
  }

  digitalWrite(PIN_ENABLE, LOW);  // Enable 74HC595 outputs
  stopAllMotors();
  initUltrasonic();

  Serial.begin(115200);
  EspSerial.begin(ESP_BAUD);
  initImu();

  lastCmdMs = millis();
  lastCtrlMs = lastCmdMs;
  lastTelMs = lastCmdMs;

  Serial.println(F("READY_UNO_L293D_OMNI"));
  printInfo(Serial);
}

void loop() {
  pollSerial(Serial, rxBuf, rxLen, sizeof(rxBuf));
  pollSerial(EspSerial, espRxBuf, espRxLen, sizeof(espRxBuf));

  updateImu();
  updateUltrasonic();
  updateControl();

  if (telEnabled && (millis() - lastTelMs >= TEL_MS)) {
    lastTelMs = millis();
    printTelemetry();
  }
}
