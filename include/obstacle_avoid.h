#pragma once
#include <Arduino.h>

// ================================================================
// NÉ VẬT CẢN (dung hợp vào State Machine + Web UI tuning)
// ================================================================

// ---------------- Chân & thông số ----------------
#define SERVO_PIN       13
#define TRIG_PIN        18
#define ECHO_PIN        17
#ifndef RGB_PIN
#define RGB_PIN         48   // đổi thành 38 nếu board dùng LED ở chân 38
#endif

#define SERVO_CENTER    90
#define SERVO_LEFT      150  // nếu servo gắn ngược thì đổi 2 số này cho nhau
#define SERVO_RIGHT     20

#define OBSTACLE_CM     18   // giá trị mặc định ban đầu cho g_obstacleCm

// Thông số đường cong (hiệu suất cao từ obstacle_avoid.h)
#define ARC_FAST        230  // bánh ngoài khi bẻ
#define ARC_SLOW         60  // bánh trong khi bẻ
#define OUT_MIN_MS      300  // bẻ ra tối thiểu
#define OUT_MAX_MS     1000  // bẻ ra tối đa (vật rất to)
#define OUT_EXTRA_MS     80  // bẻ thêm sau khi thoáng, chừa lề cho thân xe
#define DIAG_MAX_MS    2200  // đi chéo tối đa
#define TAIL_MS         350  // đi thêm sau khi hết thấy vật, cho đuôi xe qua

// ---------------- Phụ thuộc từ file chính ----------------
void setMotors(int leftSpeed, int rightSpeed);
int  readLinePosition(bool &hasLine);

extern int   TURN_SPEED;
extern float lastError;
extern float integral;
extern int   lastLineDirection;
extern bool  wasLost;
extern volatile int g_obstacleCm;
extern volatile RobotState currentState;
extern float g_lastDistCm;
extern uint8_t g_obsHits;
bool emergencyStopPressed();

// ---------------- Biến của phần né vật cản ----------------
float    speedScale = 1.0f;   // 1.0 = full tốc, giảm dần khi gần vật cản
uint32_t noAvoidUntil = 0;

// ================================================================
void obstacleInit() {
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  ledcAttach(SERVO_PIN, 50, 14);   // ESP32 Arduino core 3.x
  ledcWrite(SERVO_PIN, (uint32_t)((uint64_t)map(SERVO_CENTER, 0, 180, 500, 2400) * 16383 / 20000));
}

void servoWrite(int angle) {
  angle = constrain(angle, 0, 180);
  uint32_t us = map(angle, 0, 180, 500, 2400);
  ledcWrite(SERVO_PIN, (uint32_t)((uint64_t)us * 16383 / 20000));
}

// Trả về cm, 999 nếu không thấy gì trong tầm timeout
float readDistanceCm(uint32_t timeoutUs = 5800) {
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

// Quét servo vùng thoát từ 'from' đến 'to' rồi quay lại, trả về độ thoáng trung bình [0..100]
// (tránh lỗi 1 điểm dính mép vật trước mặt kéo tụt toàn bộ hướng thoáng)
float sweepClearScore(int from, int to) {
  float sum = 0;
  int n = 0;
  int dir = (to > from) ? 1 : -1;

  servoWrite(from);
  delay(250);

  int cnt = 0;
  for (int a = from; (dir > 0) ? (a <= to) : (a >= to); a += dir * 3) {
    servoWrite(a);
    delay(12);
    if (++cnt % 2 == 0) {
      float d = readDistanceCm(9000);
      sum += (d > 100.0f) ? 100.0f : d;
      n++;
    }
  }
  for (int a = to; (dir > 0) ? (a >= from) : (a <= from); a -= dir * 3) {
    servoWrite(a);
    delay(12);
    if (++cnt % 2 == 0) {
      float d = readDistanceCm(9000);
      sum += (d > 100.0f) ? 100.0f : d;
      n++;
    }
  }
  return (n > 0) ? (sum / n) : 0.0f;
}

void brakeHard() {
  setMotors(-200, -200);
  delay(50);
  setMotors(0, 0);
  delay(40);
}

void arcTurn(bool toLeft, uint32_t ms) {
  if (toLeft) setMotors(ARC_SLOW, ARC_FAST);
  else        setMotors(ARC_FAST, ARC_SLOW);
  delay(ms);
}

void avoidObstacle() {
  brakeHard();
  neopixelWrite(RGB_PIN, 40, 0, 40);

  // Quét vùng thoát hai bên (bỏ qua vùng chính diện 75..105 bị vật trước mặt che)
  float dl = sweepClearScore(115, SERVO_LEFT);
  float dr = sweepClearScore(65,  SERVO_RIGHT);
  Serial.printf("do thoang: trai=%.1f phai=%.1f -> chon %s\n",
                dl, dr, (dl >= dr) ? "TRAI" : "PHAI");
  bool goLeft = (dl >= dr);

  // 1. Bẻ ra đến khi phía trước thoáng
  servoWrite(SERVO_CENTER);
  delay(150);
  if (goLeft) setMotors(ARC_SLOW, ARC_FAST);
  else        setMotors(ARC_FAST, ARC_SLOW);
  uint32_t t0 = millis();
  int clearCnt = 0;
  while (millis() - t0 < OUT_MAX_MS) {
    if (emergencyStopPressed()) return;
    float d = readDistanceCm(5800);
    clearCnt = (d > 50) ? clearCnt + 1 : 0;
    if (millis() - t0 > OUT_MIN_MS && clearCnt >= 2) break;
    delay(10);
  }
  delay(OUT_EXTRA_MS);
  uint32_t outMs = millis() - t0;

  // 2. Đi chéo, servo nhìn vào vật, hết thấy vật thì đi thêm TAIL_MS
  int sideAngle = goLeft ? SERVO_RIGHT : SERVO_LEFT;
  servoWrite(sideAngle);
  setMotors(170, 170);
  bool seen = false;
  int lostCnt = 0;
  t0 = millis();
  while (millis() - t0 < DIAG_MAX_MS) {
    if (emergencyStopPressed()) return;
    float d = readDistanceCm(5800);
    if (d < 45) { seen = true; lostCnt = 0; }
    else if (seen && millis() - t0 > 200) {
      if (++lostCnt >= 2) break;
    }
    if (!seen && millis() - t0 > 700) break;
    delay(15);
  }
  if (seen) delay(TAIL_MS);
  servoWrite(SERVO_CENTER);

  // 3. Bẻ ngược lại đúng gấp đôi góc đã bẻ ra
  arcTurn(!goLeft, outMs * 2);

  // 4. Chạy chéo về line, thấy line là dừng
  bool h = false;
  uint32_t ts = millis();
  setMotors(170, 170);
  while (millis() - ts < 2500) {
    if (emergencyStopPressed()) return;
    readLinePosition(h);
    if (h) break;
  }

  // 5. Chưa thấy line thì xoay nhẹ về phía line để tìm
  if (!h) {
    ts = millis();
    setMotors(goLeft ? TURN_SPEED : -TURN_SPEED, goLeft ? -TURN_SPEED : TURN_SPEED);
    while (millis() - ts < 1200) {
      if (emergencyStopPressed()) return;
      readLinePosition(h);
      if (h) break;
    }
  }

  integral = 0;
  lastError = 0;
  lastLineDirection = goLeft ? 1 : -1;
  wasLost = false;
  speedScale = 1.0f;
  noAvoidUntil = millis() + 1500;
  neopixelWrite(RGB_PIN, 0, 40, 0);
}

// Kiểm tra vật cản trong handleLineFollow().
// Trả về true nếu phát hiện vật cản và đã chuyển sang ROBOT_OBSTACLE_AVOID.
bool obstacleCheck() {
  static uint32_t lastPing = 0;

  if (millis() - lastPing < 25) return false;
  lastPing = millis();

  float d = readDistanceCm(5800);
  g_lastDistCm = d;

  // Giảm tốc dần từ 60cm xuống g_obstacleCm (còn 50% tốc độ)
  if (d < 60) {
    speedScale = 0.5f + 0.5f * (d - g_obstacleCm) / (60.0f - g_obstacleCm);
    speedScale = constrain(speedScale, 0.5f, 1.0f);
  } else {
    speedScale = 1.0f;
  }

  if (millis() < noAvoidUntil) {
    g_obsHits = 0;
    return false;
  }

  if (d < g_obstacleCm) g_obsHits++;
  else if (g_obsHits > 0) g_obsHits--;

  bool sharpTurn = fabs(lastError) > 1800;
  if ((g_obsHits >= 2 && !sharpTurn) || (d < 12 && !sharpTurn)) {
    g_obsHits = 0;
    Serial.printf(">>> NE VAT CAN d=%.1f\n", d);
    currentState = ROBOT_OBSTACLE_AVOID;
    return true;
  }
  return false;
}
