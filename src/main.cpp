#include <Arduino.h>

// ================================================================
// 1. CẤU HÌNH CHÂN PHẦN CỨNG (Theo file config.h của bạn)
// ================================================================
// TB6612FNG
#define PWMA_PIN 39
#define AIN2_PIN 40
#define AIN1_PIN 41
#define BIN1_PIN 42
#define BIN2_PIN 2
#define PWMB_PIN 1

// Cảm biến QTR-5RC (Từ Trái -> Phải)
const uint8_t SENSOR_PINS[5] = {4, 5, 6, 7, 8};
#define QTR_TIMEOUT_US 1500

// Nút nhấn & LED báo trạng thái trên ESP32-S3
#define BTN_MODE_PIN 14
#define SERVO_PIN       13
#define TRIG_PIN        18
#define ECHO_PIN        17

#define SERVO_CENTER    90
#define SERVO_LEFT      150   // nếu servo gắn ngược thì đổi 2 số này cho nhau
#define SERVO_RIGHT     20

#define ARC_BACK_SLOW    70   // bánh trong khi bẻ về, để không xoay quanh đuôi vật
#define SIDE_SEEN_CM     60   // thay số 45 cứng trong bước 2
#define LOST_NEED         4   // thay số 2 cứng trong bước 2
#define OBS_CONFIRM       3   // số lần đo liên tiếp
#define IGNORE_MS       600
#define CURVE_ERR_LIMIT 700   // thu hẹp ngưỡng coi là chạy thẳng (cũ 800)
#define OBSTACLE_CM     13    // giảm khoảng cách né vật cản (cũ 18cm)
#define SLOW_DOWN_CM    35    // chỉ bắt đầu giảm tốc khi vật cách < 35cm (cũ 60cm)
#define VERY_CLOSE_CM    8    // ngưỡng cực gần cần >= 2 lần đo xác nhận (cũ 12cm)
volatile int g_obstacleCm = OBSTACLE_CM; // mutable copy for remote tuning (Core 0 <-> Core 1)
#define WALL_TARGET_CM  10   // khoảng cách giữ với vật khi đi vòng
#define WALL_SPEED      105
#define TURN_90_MS      450   // thời gian xoay ~90° tại chỗ, phải chỉnh theo xe
#define KW              5.0f  // độ gắt khi bám vật
#define RGB_PIN 48 // Đổi thành 38 nếu board của bạn dùng LED ở chân 38

// ================================================================
// 2. CẤU HÌNH TỐC ĐỘ & THÔNG SỐ PID
// ================================================================
// Tinh chỉnh chiều quay & thứ tự cảm biến (Đổi true/false nếu xe chạy ngược)
bool INVERT_MOTOR_A = false;
bool INVERT_MOTOR_B = true;
bool SWAP_MOTORS = true;     // Đổi kênh Trái <-> Phải nếu đấu chéo dây
bool REVERSE_SENSORS = true; // Đảo thứ tự mắt 1..5 <-> 5..1

// Tốc độ (Thang PWM 0 - 255)
volatile int BASE_SPEED = 190; // Tốc độ chạy thẳng cơ bản (Core 0 <-> Core 1)
int MAX_SPEED = 255;  // Tốc độ tối đa cho bánh ngoài khi cua
int TURN_SPEED = 160; // Tốc độ xoay tìm line khi bị mất dấu hoàn toàn

// Hệ số PID (Cần tinh chỉnh thực tế theo độ nặng khung xe & điện áp pin)
volatile float Kp = 0.095; // Độ nhạy bẻ lái theo mức độ lệch (Core 0 <-> Core 1)
volatile float Kd = 0.550; // Lực hãm chống văng đuôi khi vào cua gắt (Core 0 <-> Core 1)
volatile float Ki = 0.000; // Thường để 0 với xe dò line tốc độ trung bình (Core 0 <-> Core 1)

// Ngưỡng nhận diện vạch đen (0 - 1000 sau hiệu chuẩn)
volatile uint16_t LINE_THRESHOLD = 300; // mutable for remote tuning (Core 0 <-> Core 1)
const bool LINE_IS_BLACK = true; // true: vạch đen nền trắng | false: vạch trắng nền đen

// ================================================================
// 3. BIẾN TOÀN CỤC
// ================================================================
uint16_t sensorMin[5] = {1500, 1500, 1500, 1500, 1500};
uint16_t sensorMax[5] = {0, 0, 0, 0, 0};
uint16_t sensorValues[5];
float speedScale = 1.0f;   // 1.0 = full tốc, giảm dần khi gần vật cản
uint32_t ignoreUntil = 0;
uint8_t g_obsHits = 0;

float lastError = 0;
float integral = 0;
int lastLineDirection = 0; // -1: lệch trái lần cuối, 1: lệch phải lần cuối
bool wasLost = false;

// ================================================================
// Shared telemetry & state (defined in include/shared_data.h)
// ================================================================
#include "shared_data.h"
#include "event_logger.h"
#include "wifi_debug.h"
#include <Preferences.h>

// Last PWM values captured from followLine() for telemetry (observation only, no logic change)
int g_lastPwmL = 0;
int g_lastPwmR = 0;
float g_lastDistCm = 999.0f;

volatile RobotState currentState = ROBOT_CALIBRATING; // khởi đầu từ hiệu chuẩn

// ================================================================
// NVS / Preferences (remote parameter persistence)
// ================================================================
Preferences g_prefs;

static const char* kPrefsNamespace = "linebot";
static const char* kKeyKp = "kp";
static const char* kKeyKi = "ki";
static const char* kKeyKd = "kd";
static const char* kKeyBaseSpeed = "basespeed";
static const char* kKeyObstacleCm = "obstaclecm";
static const char* kKeyLineThreshold = "linethreshold";

// Load tunable parameters from NVS (call once in setup)
void nvsLoadParams() {
  if (!g_prefs.begin(kPrefsNamespace, false)) return;
  Kp   = g_prefs.getFloat(kKeyKp, Kp);
  Ki   = g_prefs.getFloat(kKeyKi, Ki);
  Kd   = g_prefs.getFloat(kKeyKd, Kd);
  BASE_SPEED = g_prefs.getInt(kKeyBaseSpeed, BASE_SPEED);
  g_obstacleCm = g_prefs.getInt(kKeyObstacleCm, g_obstacleCm);
  LINE_THRESHOLD = g_prefs.getUShort(kKeyLineThreshold, LINE_THRESHOLD);
  g_prefs.end();
}

// Save tunable parameters to NVS
void nvsSaveParams() {
  if (!g_prefs.begin(kPrefsNamespace, false)) return;
  g_prefs.putFloat(kKeyKp, Kp);
  g_prefs.putFloat(kKeyKi, Ki);
  g_prefs.putFloat(kKeyKd, Kd);
  g_prefs.putInt(kKeyBaseSpeed, BASE_SPEED);
  g_prefs.putInt(kKeyObstacleCm, g_obstacleCm);
  g_prefs.putUShort(kKeyLineThreshold, LINE_THRESHOLD);
  g_prefs.end();
}

// Recalculate any derived parameters after tuning (placeholder — existing values used directly)
void recalcDerivedParams() {
  // All derived values (speedScale, correction, etc.) are computed live
  // in followLine() from the current Kp/Ki/Kd/BASE_SPEED. No precomputed
  // derived state exists; this function is called after Apply/Save for
  // future extensibility.
}

// ================================================================
// Remote state-change mechanism (Core 0 -> Core 1, thread-safe)
// ================================================================
portMUX_TYPE g_stateMux = portMUX_INITIALIZER_UNLOCKED;
static RobotState g_pendingState = ROBOT_LINE_FOLLOW; // sentinel: no pending change
static bool g_stateChangePending = false;

void routeStart();   // định nghĩa trong junction_route.h

// Called from Core 0 (web UI) to request a state change
void requestStateChange(RobotState newState) {
  portENTER_CRITICAL(&g_stateMux);
  g_pendingState = newState;
  g_stateChangePending = true;
  portEXIT_CRITICAL(&g_stateMux);
}

// Called from Core 1 (start of loop) to apply pending state change
// Updates currentState + RGB LED synchronously
void applyPendingStateChange() {
  portENTER_CRITICAL(&g_stateMux);
  if (g_stateChangePending) {
    if (g_pendingState == ROBOT_LINE_FOLLOW && currentState != ROBOT_LINE_FOLLOW &&
        currentState != ROBOT_OBSTACLE_AVOID) {
      lastLineDirection = 0;
      lastError = 0;
      integral = 0;
      wasLost = false;
      speedScale = 1.0f;
      g_obsHits = 0;
      ignoreUntil = 0;
      routeStart();   // bắt đầu lượt chạy mới
    }
    currentState = g_pendingState;
    // Update RGB LED to match new state (same colors as state handlers)
    switch (currentState) {
      case ROBOT_STANDBY:      neopixelWrite(RGB_PIN, 40, 30, 0); break;
      case ROBOT_CALIBRATING:  neopixelWrite(RGB_PIN, 0, 0, 40); break;
      case ROBOT_LINE_FOLLOW:  neopixelWrite(RGB_PIN, 0, 40, 0); break;
      case ROBOT_OBSTACLE_AVOID: neopixelWrite(RGB_PIN, 40, 0, 40); break;
    }
    g_stateChangePending = false;
  }
  portEXIT_CRITICAL(&g_stateMux);
}

// ================================================================
// 4. HÀM ĐỌC & HIỆU CHUẨN CẢM BIẾN QTR-5RC
// ================================================================
void readRawSensors(uint16_t *raw) {
  for (uint8_t i = 0; i < 5; i++) {
    raw[i] = QTR_TIMEOUT_US;
    pinMode(SENSOR_PINS[i], OUTPUT);
    digitalWrite(SENSOR_PINS[i], HIGH); // Nạp đầy tụ trên cảm biến
  }
  delayMicroseconds(12); // Chờ nạp đủ 10-12us

  // Chuyển sang INPUT để đo thời gian xả tụ
  for (uint8_t i = 0; i < 5; i++) {
    pinMode(SENSOR_PINS[i], INPUT);
  }

  uint32_t startTime = micros();
  while (micros() - startTime < QTR_TIMEOUT_US) {
    uint16_t elapsed = micros() - startTime;
    bool allDone = true;
    for (uint8_t i = 0; i < 5; i++) {
      if (raw[i] == QTR_TIMEOUT_US) {
        if (digitalRead(SENSOR_PINS[i]) == LOW) {
          raw[i] = elapsed;
        } else {
          allDone = false;
        }
      }
    }
    if (allDone) break;
  }
}

// Quét qua lại vạch đen để ghi nhận mức trắng nhất và đen nhất
void calibrateSensors() {
  uint16_t raw[5];
  for (int step = 0; step < 250; step++) { // Chạy khoảng 3-4 giây
    readRawSensors(raw);
    for (uint8_t i = 0; i < 5; i++) {
      if (raw[i] < sensorMin[i]) sensorMin[i] = raw[i];
      if (raw[i] > sensorMax[i]) sensorMax[i] = raw[i];
    }
    delay(10);
  }
}

// Đọc giá trị đã chuẩn hóa về thang 0 (nền) -> 1000 (vạch line)
// Trả về vị trí từ -2000 (trái ngoài cùng) đến +2000 (phải ngoài cùng)
int readLinePosition(bool &hasLine) {
  uint16_t raw[5];
  readRawSensors(raw);

  long weightedSum = 0;
  long sum = 0;
  hasLine = false;

  for (uint8_t i = 0; i < 5; i++) {
    uint8_t idx = REVERSE_SENSORS ? (4 - i) : i;
    uint16_t val = raw[idx];

    // Ánh xạ về thang 0..1000
    long norm = 0;
    if (sensorMax[idx] > sensorMin[idx]) {
      norm = map(val, sensorMin[idx], sensorMax[idx], 0, 1000);
      norm = constrain(norm, 0, 1000);
    }

    if (!LINE_IS_BLACK) norm = 1000 - norm;
    sensorValues[i] = norm;

    if (norm > LINE_THRESHOLD) {
      hasLine = true;
    }

    // Lọc nhiễu nền nhỏ hơn 50
    if (norm > 80) {
      // Trọng số các mắt từ trái sang phải: -2000, -1000, 0, +1000, +2000
      int weight = (i - 2) * 1000;
      weightedSum += (long)norm * weight;
      sum += norm;
    }
  }

  if (!hasLine || sum == 0) {
    return (lastLineDirection < 0) ? -2000 : 2000;
  }

  int pos = weightedSum / sum;
  if (pos < -300) lastLineDirection = -1;
  else if (pos > 300) lastLineDirection = 1;

  return pos;
}

// ================================================================
// 5. ĐIỀU KHIỂN ĐỘNG CƠ TB6612FNG
// ================================================================
void setSingleMotor(uint8_t in1, uint8_t in2, uint8_t pwmPin, int speed, bool invert) {
  if (invert) speed = -speed;
  speed = constrain(speed, -255, 255);

  if (speed > 0) {
    digitalWrite(in1, HIGH);
    digitalWrite(in2, LOW);
    analogWrite(pwmPin, speed);
  } else if (speed < 0) {
    digitalWrite(in1, LOW);
    digitalWrite(in2, HIGH);
    analogWrite(pwmPin, -speed);
  } else {
    // Phanh chủ động (Short Brake) giúp xe dừng dứt khoát khi cua
    digitalWrite(in1, HIGH);
    digitalWrite(in2, HIGH);
    analogWrite(pwmPin, 0);
  }
}

void setMotors(int leftSpeed, int rightSpeed) {
  if (SWAP_MOTORS) {
    setSingleMotor(AIN1_PIN, AIN2_PIN, PWMA_PIN, rightSpeed, INVERT_MOTOR_A);
    setSingleMotor(BIN1_PIN, BIN2_PIN, PWMB_PIN, leftSpeed, INVERT_MOTOR_B); 
  } else {
    setSingleMotor(AIN1_PIN, AIN2_PIN, PWMA_PIN, leftSpeed, INVERT_MOTOR_A);
    setSingleMotor(BIN1_PIN, BIN2_PIN, PWMB_PIN, rightSpeed, INVERT_MOTOR_B);
  }
}
// ================================================================
// NÉ VẬT CẢN
// ================================================================
void servoWrite(int angle) {
  angle = constrain(angle, 0, 180);
  uint32_t us = map(angle, 0, 180, 500, 2400);
  ledcWrite(SERVO_PIN, (uint32_t)((uint64_t)us * 16383 / 20000));
}

// Trả về cm, 999 nếu không thấy gì trong tầm timeout
float readDistanceCm(uint32_t timeoutUs = 3500) {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);
  uint32_t d = pulseIn(ECHO_PIN, HIGH, timeoutUs);
  if (d == 0) return 999;
  return d * 0.0343f / 2.0f;
}

float readMedian3() {
  float a = readDistanceCm(); delay(15);
  float b = readDistanceCm(); delay(15);
  float c = readDistanceCm();
  return max(min(a, b), min(max(a, b), c));
}

void turnInPlace(bool left, int ms) {
  if (left) setMotors(-TURN_SPEED, TURN_SPEED);
  else      setMotors(TURN_SPEED, -TURN_SPEED);
  delay(ms);
  setMotors(0, 0);
  delay(80);
}

bool obstacleAhead(float lineErr) {
  static uint8_t cnt = 0;
  if (millis() < ignoreUntil || fabs(lineErr) > CURVE_ERR_LIMIT) {
    cnt = 0;
    return false;
  }
  float d = readDistanceCm(2500);
  cnt = (d < g_obstacleCm) ? cnt + 1 : 0;
  if (cnt >= OBS_CONFIRM) { cnt = 0; return true; }
  return false;
}

bool confirmObstacle() {
  servoWrite(SERVO_CENTER);
  delay(120);
  float mn = 999, mx = 0;
  int hit = 0;
  for (int i = 0; i < 5; i++) {
    float d = readDistanceCm(3000);
    if (d < g_obstacleCm + 8) hit++;
    mn = min(mn, d);
    mx = max(mx, d);
    delay(40);
  }
  return (hit >= 4) && (mx - mn < 4.0f);
}
// Quét servo từ góc 'from' đến 'to' rồi quay lại, trả về khoảng cách GẦN NHẤT thấy được
// Quét mượt từ 'from' đến 'to' rồi quay lại, trả về khoảng cách GẦN NHẤT
float sweepMin(int from, int to) {
  float m = 999, m2 = 999;                  // m: nhỏ nhất (như cũ), m2: nhỏ nhì
  int dir = (to > from) ? 1 : -1;

  servoWrite(from);
  delay(250);

  int cnt = 0;
  for (int a = from; (dir > 0) ? (a <= to) : (a >= to); a += dir * 3) {
    servoWrite(a);
    delay(12);
    if (++cnt % 2 == 0) {                   // cũ % 4, đổi % 2 vì góc quét hẹp
      float d = readDistanceCm(4000);
      if (d < m)       { m2 = m; m = d; }
      else if (d < m2) { m2 = d; }
    }
  }
  for (int a = to; (dir > 0) ? (a >= from) : (a <= from); a -= dir * 3) {
    servoWrite(a);
    delay(12);
    if (++cnt % 2 == 0) {
      float d = readDistanceCm(4000);
      if (d < m)       { m2 = m; m = d; }
      else if (d < m2) { m2 = d; }
    }
  }
  return m2;                                // cần thấy vật ≥ 2 lần mới tính
}

void brakeHard() {
  setMotors(-200, -200);   // đảo chiều ngắn để triệt quán tính
  delay(50);
  setMotors(0, 0);
  delay(40);
}
// ---- đo thực tế rồi chỉnh 3 số này ----
// ---- thông số đường cong (chỉnh khi chạy thử) ----
#define ARC_FAST     210   // bánh ngoài khi bẻ
#define ARC_SLOW      10   // bánh trong khi bẻ
#define ARC_OUT_MS   450   // thời gian bẻ ra ngoài (~45°)
#define DIAG_MS      550   // đi thẳng chéo qua vật
#define ARC_BACK_MS  900   // bẻ ngược lại, = khoảng 2 lần ARC_OUT_MS
#define OUT_MIN_MS    300
#define OUT_MAX_MS    1000
#define OUT_EXTRA_MS  80
#define DIAG_MAX_MS   2200
#define TAIL_MS         700    // cũ 350

void arcTurn(bool toLeft, uint32_t ms) {
  if (toLeft) setMotors(ARC_SLOW, ARC_FAST);   // bánh phải nhanh -> rẽ trái
  else        setMotors(ARC_FAST, ARC_SLOW);
  delay(ms);
}

void avoidObstacle() {
  brakeHard();
  neopixelWrite(RGB_PIN, 40, 0, 40);

  if (!confirmObstacle()) {                // người / vật di chuyển / nhiễu
    ignoreUntil = millis() + IGNORE_MS;
    return;                                // quay lại dò line như cũ
  }

  float dl = sweepMin(135, SERVO_LEFT);
  float dr = sweepMin(45,  SERVO_RIGHT);
  Serial.printf("quet: trai=%.1f phai=%.1f\n", dl, dr);
  bool goLeft = (dl >= dr);

  // 1. Bẻ ra đến khi phía trước thoáng (vật to thì bẻ lâu hơn)
  servoWrite(SERVO_CENTER);
  delay(150);
  if (goLeft) setMotors(ARC_SLOW, ARC_FAST);
  else        setMotors(ARC_FAST, ARC_SLOW);
  uint32_t t0 = millis();
  int clearCnt = 0;
  while (millis() - t0 < OUT_MAX_MS) {
    float d = readDistanceCm(4000);
    clearCnt = (d > 50 && d < 900) ? clearCnt + 1 : 0;  // bỏ qua giá trị timeout 999cm
    if (millis() - t0 > OUT_MIN_MS && clearCnt >= 2) break;
    delay(10);
  }
  delay(OUT_EXTRA_MS);
  uint32_t outMs = millis() - t0;

  // 2. Đi chéo, servo nhìn vào vật, hết thấy vật thì đi thêm TAIL_MS
  int sideAngle = goLeft ? SERVO_RIGHT : SERVO_LEFT;
  servoWrite(sideAngle);
  setMotors(WALL_SPEED + 40, WALL_SPEED + 40);
  bool seen = false;
  int lostCnt = 0;
  t0 = millis();
  while (millis() - t0 < DIAG_MAX_MS) {
    float d = readDistanceCm(4000);
    if (d < SIDE_SEEN_CM) { seen = true; lostCnt = 0; }      // cũ: d < 45
    else if (seen && millis() - t0 > 200) {
      if (++lostCnt >= LOST_NEED) break;                     // cũ: >= 2
    }
    if (!seen && millis() - t0 > 700) break;
    delay(15);
  }
  if (seen) delay(TAIL_MS);
  servoWrite(SERVO_CENTER);

  // 3. Bẻ ngược lại gấp đôi góc đã bẻ ra, vừa bẻ vừa canh đuôi vật
  servoWrite(sideAngle);
  delay(60);
  uint32_t ta = millis();
  while (millis() - ta < outMs * 2) {
    if (!goLeft) setMotors(ARC_BACK_SLOW, ARC_FAST);         // bẻ về trái
    else         setMotors(ARC_FAST, ARC_BACK_SLOW);         // bẻ về phải
    if (readDistanceCm(3000) < g_obstacleCm) {               // đuôi vật còn sát hông
      setMotors(WALL_SPEED + 40, WALL_SPEED + 40);
      delay(40);
      ta += 40;                                              // bù thời gian bẻ
    }
    delay(10);
  }
  servoWrite(SERVO_CENTER);

  // 4. Chạy chéo về line, thấy line là dừng
  bool h = false;
  uint32_t ts = millis();
  setMotors(WALL_SPEED + 40, WALL_SPEED + 40);
  while (millis() - ts < 2500) {
    readLinePosition(h);
    if (h) break;
  }

  // 5. Chưa thấy line thì xoay nhẹ về phía line để tìm
  if (!h) {
    ts = millis();
    setMotors(goLeft ? TURN_SPEED : -TURN_SPEED, goLeft ? -TURN_SPEED : TURN_SPEED);
    while (millis() - ts < 1200) {
      readLinePosition(h);
      if (h) break;
    }
  }

  integral = 0;
  lastError = 0;
  lastLineDirection = goLeft ? 1 : -1;
  wasLost = false;
  speedScale = 1.0f;
  neopixelWrite(RGB_PIN, 0, 40, 0);
}
#include "junction_route.h"   // ngã rẽ + lộ trình + khôi phục mất line

void getRouteCStr(char* out, size_t maxLen) {
  if (!out || maxLen == 0) return;
  size_t n = (routeLen < maxLen - 1) ? routeLen : (maxLen - 1);
  for (size_t i = 0; i < n; i++) {
    switch (route[i]) {
      case J_STRAIGHT: out[i] = 'S'; break;
      case J_LEFT:     out[i] = 'L'; break;
      case J_RIGHT:    out[i] = 'R'; break;
      case J_STOP:     out[i] = 'X'; break;
      default:         out[i] = '?'; break;
    }
  }
  out[n] = '\0';
}

void setRouteCStr(const char* str) {
  if (str) loadRoute(str);
}

static void fillTelemetrySnap(TelemetrySnapshot& snap, uint32_t ts, int32_t pL, int32_t pR, float distCm) {
  snap.timestampMs = ts;
  for (int i = 0; i < 5; i++) snap.sensors[i] = sensorValues[i];
  snap.error = (int32_t)lastError;
  snap.pwmL = pL;
  snap.pwmR = pR;
  snap.distanceCm = distCm;
  snap.currentState = currentState;
  snap.sideL = readSide(false);
  snap.sideR = readSide(true);
  snap.juncCount = juncCount;
  snap.routeIdx = routeIdx;
  snap.routeLen = routeLen;
  snap.obsHits = g_obsHits;
  snap.speedScale = speedScale;
}

// ================================================================
// 6. CHƯƠNG TRÌNH CHÍNH
// ================================================================
void setup() {

  Serial.begin(115200);

  pinMode(AIN1_PIN, OUTPUT);
  pinMode(AIN2_PIN, OUTPUT);
  pinMode(PWMA_PIN, OUTPUT);
  pinMode(BIN1_PIN, OUTPUT);
  pinMode(BIN2_PIN, OUTPUT);
  pinMode(PWMB_PIN, OUTPUT);

  pinMode(BTN_MODE_PIN, INPUT_PULLUP);
  analogWriteFrequency(PWMA_PIN, 20000);
  analogWriteFrequency(PWMB_PIN, 20000);
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  sideInit();                      // mắt dò line bên trái/phải (GPIO 9, 10)
  ledcAttach(SERVO_PIN, 50, 14);   // core 3.x
  servoWrite(SERVO_CENTER);
  setMotors(0, 0);

  // Khởi động state machine: hiệu chuẩn -> chờ nút -> bám line
  currentState = ROBOT_CALIBRATING;

  // --- Tải thông số từ NVS ---
  nvsLoadParams();

  // --- Khởi động Event Logger (Core 0 flash writer + LittleFS) ---
  eventLoggerInit();

  // --- Khởi động WiFi AP & Web Dashboard (Core 0) ---
  wifi_debugInit();
}
void followLine() {
  bool hasLine = false;
  int position = readLinePosition(hasLine);

  // Xe văng hẳn khỏi line ở góc cua gắt
  if (!hasLine) {
    integral = 0;
    if (!wasLost) {
      neopixelWrite(RGB_PIN, 40, 0, 0);
      wasLost = true;
      if (recoverLine()) {                   // vượt đoạn đứt / quét tìm line, chọn hướng theo mắt bên
        position = readLinePosition(hasLine);
        lastError = position;                // tránh cú giật D khi tìm lại được line
      }
      if (currentState == ROBOT_STANDBY) return;   // đã dừng vì mất line quá lâu
    }
  }
  if (!hasLine) {
    lastError = (lastLineDirection < 0) ? -2000 : 2000;
    if (lastLineDirection < 0) {
      setMotors(-TURN_SPEED, TURN_SPEED + 40);
    } else {
      setMotors(TURN_SPEED + 40, -TURN_SPEED);
    }
    return;                                  // <-- thiếu dòng này
  }                                          // <-- và dấu đóng này

  if (wasLost) { neopixelWrite(RGB_PIN, 0, 40, 0); wasLost = false; lastError = (float)position; }

  // PID (mục tiêu position = 0)
  float error = (float)position;
  integral += error;
  integral = constrain(integral, -5000, 5000);
  float derivative = error - lastError;
  lastError = error;

  float correction = (Kp * error) + (Ki * integral) + (Kd * derivative);

  int dynamicBase = BASE_SPEED - (abs(position) / 12);
  dynamicBase = constrain(dynamicBase, 90, BASE_SPEED);
  dynamicBase = (int)(dynamicBase * speedScale);

  int leftSpeed = dynamicBase + (int)correction;
  int rightSpeed = dynamicBase - (int)correction;

  int over = max(leftSpeed, rightSpeed) - MAX_SPEED;
  if (over > 0) { leftSpeed -= over; rightSpeed -= over; }
  leftSpeed = constrain(leftSpeed, -MAX_SPEED, MAX_SPEED);
  rightSpeed = constrain(rightSpeed, -MAX_SPEED, MAX_SPEED);

  // Capture PWM for telemetry (observation only, no logic change)
  g_lastPwmL = leftSpeed;
  g_lastPwmR = rightSpeed;

  setMotors(leftSpeed, rightSpeed);
}

// ================================================================
// State Machine Handlers (Core 1 — 100% original logic preserved)
// ================================================================

void handleCalibrate() {
  // LED XANH DƯƠNG: hiệu chuẩn cảm biến (giữ nguyên logic từ setup gốc)
  neopixelWrite(RGB_PIN, 0, 0, 40);
  Serial.println("Dang hieu chuan QTR-5RC... Hay dua cam bien quet qua vach den!");
  calibrateSensors();

  // Gửi telemetry sau khi hiệu chuẩn xong (cảm biến đã có giá trị)
  TelemetrySnapshot snap;
  g_lastDistCm = readDistanceCm(3500);
  fillTelemetrySnap(snap, millis(), 0, 0, g_lastDistCm);
  telemetryWriteSnapshot(snap);
  eventLoggerObserve(snap);
  wifi_debugBroadcast(snap);

  currentState = ROBOT_STANDBY;
}

void handleStandby() {
  // LED VÀNG: chờ nhấn nút GPIO 14 (giữ nguyên logic từ setup gốc)
  neopixelWrite(RGB_PIN, 40, 30, 0);
  Serial.println("Hieu chuan xong! Nhan nut (GPIO 14) de bat dau chay.");

  static uint32_t lastTelemetryMs = 0;
  static bool standbyMsgPrinted = false;

  // In thông báo chỉ 1 lần (tránh spam Serial)
  if (!standbyMsgPrinted) {
    standbyMsgPrinted = true;
  }

  // Vòng chờ không chặn: đọc cảm biến + cập nhật telemetry ~20Hz trong khi chờ nút
  while (digitalRead(BTN_MODE_PIN) == HIGH) {
    applyPendingStateChange();
    if (currentState != ROBOT_STANDBY) {
      standbyMsgPrinted = false;
      return;
    }
    uint32_t now = millis();
    if (now - lastTelemetryMs >= 50) {          // ~20 Hz
      lastTelemetryMs = now;
      setMotors(0, 0);                           // moteur dừng hoàn toàn

      // Đọc cảm biến và khoảng cách (không thay đổi biến điều khiển)
      bool hasLine = false;
      readLinePosition(hasLine);
      float d = readDistanceCm(3500);
    g_lastDistCm = d;

      // Cập nhật TelemetrySnapshot và gửi qua WebSocket
      TelemetrySnapshot snap;
      g_lastDistCm = d;
      fillTelemetrySnap(snap, now, 0, 0, d);
      telemetryWriteSnapshot(snap);
      eventLoggerObserve(snap);
      wifi_debugBroadcast(snap);
    }
    delay(10);
  }
  delay(300); // Chống dội phím & kịp rút tay ra

  // LED XANH LÁ: bắt đầu bám line
  neopixelWrite(RGB_PIN, 0, 40, 0);
  lastLineDirection = 0;
  lastError = 0;
  integral = 0;
  wasLost = false;
  speedScale = 1.0f;
  g_obsHits = 0;
  ignoreUntil = 0;
  routeStart();                              // reset route/đếm ngã rẽ/đồng hồ chạy
  currentState = ROBOT_LINE_FOLLOW;
  standbyMsgPrinted = false; // reset cho lần sau nếu quay lại STANDBY
}

void handleLineFollow() {
  static uint32_t lastPing = 0;

  if (millis() - lastPing >= 25) {              // cũ 60ms: đo nhanh gấp 2,4 lần
    lastPing = millis();
    float d = readDistanceCm(3500);

    // Giảm tốc dần từ SLOW_DOWN_CM (35cm) xuống g_obstacleCm (13cm)
    if (d < SLOW_DOWN_CM) {
      float span = max(1.0f, (float)(SLOW_DOWN_CM - g_obstacleCm));
      speedScale = 0.5f + 0.5f * (d - g_obstacleCm) / span;
      speedScale = constrain(speedScale, 0.5f, 1.0f);
    } else {
      speedScale = 1.0f;
    }

    bool sharpTurn = fabs(lastError) > CURVE_ERR_LIMIT;
    if (millis() < ignoreUntil || sharpTurn) {  // đang cua gấp hoặc vừa loại nhiễu: xóa bộ đếm
      g_obsHits = 0;
    } else {
      if (d < g_obstacleCm) g_obsHits++;
      else if (g_obsHits > 0) g_obsHits--;

      bool veryClose = (d < VERY_CLOSE_CM) && (g_obsHits >= 2);
      if (g_obsHits >= OBS_CONFIRM || veryClose) {
        g_obsHits = 0;
        Serial.printf(">>> NE VAT CAN d=%.1f\n", d);
        currentState = ROBOT_OBSTACLE_AVOID;
        return;
      }
    }
  }

  if (runStopCheck()) return;                           // điều kiện dừng tùy chỉnh
  if (junctionDetect()) { handleJunction(); return; }   // ngã rẽ / góc cua gắt (blocking như né vật cản)

  followLine();
  if (!wasLost) errHistPush(lastError);
}

void handleObstacleAvoid() {
  // Gọi hàm né vật cản gốc (blocking, giữ nguyên 100% logic)
  avoidObstacle();
  g_obsHits = 0;
  juncCooldownUntil = millis() + JUNC_COOLDOWN_MS; // tránh mắt bên quẹt line khi nhập lại bị nhận nhầm ngã rẽ
  currentState = ROBOT_LINE_FOLLOW;
}

// ================================================================
// 7. VÒNG LẬP CHÍNH (State Machine, Core 1)
// ================================================================
void loop() {
  // Apply any pending state change requested from Core 0 (web UI)
  applyPendingStateChange();

  switch (currentState) {
    case ROBOT_CALIBRATING:
      handleCalibrate();
      break;
    case ROBOT_STANDBY:
      handleStandby();
      break;
    case ROBOT_LINE_FOLLOW:
      handleLineFollow();
      break;
    case ROBOT_OBSTACLE_AVOID:
      handleObstacleAvoid();
      break;
  }

  // --- Non-intrusive observer (end of Core 1 control cycle) ---
  // Reads telemetry, detects maneuvers, pushes to RAM ring buffer.
  // Does NOT mutate any control variables.
  TelemetrySnapshot snap;
  fillTelemetrySnap(snap, millis(), g_lastPwmL, g_lastPwmR, g_lastDistCm);
  telemetryWriteSnapshot(snap);
  eventLoggerObserve(snap);
  wifi_debugBroadcast(snap);
}