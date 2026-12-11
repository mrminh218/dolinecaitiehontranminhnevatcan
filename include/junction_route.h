// ================================================================
// junction_route.h  -  Ngã rẽ + lộ trình cho xe dò line (ESP32-S3)
// 2 mắt dò line digital ở hai bên: chân 9 (trái), 10 (phải)
//
// #include file này SAU khi đã khai báo: enum state,
// sensorValues, lastError, integral, lastLineDirection, wasLost, speedScale,
// currentState, WALL_SPEED, TURN_SPEED, RGB_PIN, và các hàm
// setMotors(), readLinePosition(bool&), brakeHard().
// ================================================================
#pragma once

// ---------------- 1. PHẦN CỨNG ----------------
#define SIDE_L_PIN 9
#define SIDE_R_PIN 10
bool SIDE_ACTIVE_HIGH  = true;    // true: thấy vạch đen -> chân = HIGH
bool SWAP_SIDE_SENSORS = false;   // đổi nếu gắn nhầm trái/phải

// ---------------- 2. THÔNG SỐ ----------------
#define JUNC_HI            600    // mắt chính "chắc chắn là vạch" (nền trắng thật < 120)
#define BOX_HI             850    // mắt chính coi là đen đặc (ô đích)
#define JUNC_CONFIRM_MS     18    // mắt bên phải sáng liên tục ngần này ms
#define JUNC_REARM_MS       30    // cả 2 mắt bên tắt liên tục ngần này ms mới bắt ngã rẽ tiếp
#define JUNC_COOLDOWN_MS   300
#define JUNC_MAX_ERR       700    // |lastError| lớn hơn mức này thì bỏ qua (chống nhiễu)
#define JUNC_CREEP_MS      120    // nhích từ lúc phanh đến khi trục bánh trùng tâm ngã rẽ (PHẢI CHỈNH)
#define JUNC_CLEAR_MAX_MS  400    // đi thẳng qua ngã rẽ tối đa
#define JUNC_TURN_MIN_MS    70    // thời gian xoay tối thiểu để rời hẳn line cũ trước khi bắt line mới
#define JUNC_TURN_MAX_MS  1500    // xoay tối đa trước khi bỏ cuộc
#define GAP_STRAIGHT_MS    130    // mất line: đi thẳng vượt đoạn đứt trước khi quay tìm
#define SEARCH_MAX_MS     1800    // tổng thời gian tìm line trước khi bỏ cuộc
#define U_CREEP_MS         150    // cua chữ U: tiến vào giữa đáy chữ U trước khi xoay
#define U_CREEP_SPEED      130    // tốc độ tiến vào giữa đáy chữ U
#define U_SPIN_SPEED       155    // tốc độ xoay nhảy sang nhánh đối diện
#define U_SPIN_MIN_MS      140    // thời gian xoay tối thiểu để thoát khỏi mép đáy cũ
#define U_SPIN_MAX_MS     1000    // thời gian xoay tối đa một chiều tìm nhánh bên cạnh
#define U_ALIGN_MS          55    // xoay thêm ngắn sau khi mắt giữa chạm vạch để thân xe song song nhánh ra

// ---------------- 3. ĐIỀU KIỆN DỪNG (tùy chỉnh) ----------------
bool     JUNCTION_ENABLED      = true;   // false: tắt hẳn xử lý ngã rẽ
bool     STOP_AT_ROUTE_END     = true;   // hết route mà gặp ngã rẽ: true dừng, false đi thẳng nếu có thể
bool     STOP_ON_BLACK_BOX     = true;   // gặp ô đen đặc (đích) thì dừng
bool     ROUTE_MISMATCH_STOP   = true;   // route không khớp thực tế: true dừng, false đi theo hình dạng thực
uint32_t STOP_AFTER_MS         = 0;      // 0 = tắt; tổng thời gian chạy (ms)
uint8_t  STOP_AFTER_JUNCTIONS  = 0;      // 0 = tắt; dừng sau N ngã rẽ đã xử lý
uint32_t STOP_ON_LOST_MS       = 0;      // 0 = không dừng (sau SEARCH_MAX_MS quay về kiểu xoay cũ); >0 = dừng sau ngần này ms
bool   (*userStopCheck)()      = nullptr; // hàm riêng: trả true thì dừng

// ---------------- 4. LỘ TRÌNH ----------------
enum JuncAction : uint8_t { J_STRAIGHT, J_LEFT, J_RIGHT, J_STOP };
#define ROUTE_MAX 32
JuncAction route[ROUTE_MAX] = { J_STRAIGHT, J_LEFT, J_RIGHT, J_STOP };
uint8_t  routeLen = 4;
uint8_t  routeIdx = 0;
uint8_t  juncCount = 0;
uint32_t runStartMs = 0;
uint32_t juncCooldownUntil = 0;
bool     juncArmed = true;

// Trạng thái nội bộ của junctionDetect() (tách ra ngoài để reset sạch mỗi lượt chạy)
uint32_t juncSince = 0;
uint32_t juncClearSince = 0;
bool     juncSinceActive = false;
bool     juncClearActive = false;

// Lịch sử error để đoán hướng khi mất line
float errHist[8] = {0};
uint8_t errHistIdx = 0;
void errHistPush(float e) { errHist[errHistIdx++ & 7] = e; }
float errTrend() { float s = 0; for (int i = 0; i < 8; i++) s += errHist[i]; return s; }

// Nạp route từ chuỗi: S thẳng, L trái, R phải, X dừng. Ví dụ loadRoute("SLRX");
void loadRoute(const char* s) {
  routeLen = 0;
  for (; *s && routeLen < ROUTE_MAX; s++) {
    switch (toupper(*s)) {
      case 'S': route[routeLen++] = J_STRAIGHT; break;
      case 'L': route[routeLen++] = J_LEFT;     break;
      case 'R': route[routeLen++] = J_RIGHT;    break;
      case 'X': route[routeLen++] = J_STOP;     break;
      default: break;
    }
  }
  routeIdx = 0;
}

// GỌI khi bắt đầu một lượt chạy (lúc chuyển STANDBY -> LINE_FOLLOW)
void routeStart() {
  routeIdx = 0;
  juncCount = 0;
  runStartMs = millis();
  juncCooldownUntil = 0;
  juncArmed = true;
  juncSince = 0;
  juncClearSince = 0;
  juncSinceActive = false;
  juncClearActive = false;
  for (int i = 0; i < 8; i++) errHist[i] = 0;
  errHistIdx = 0;
}

// ---------------- 5. HÀM PHỤ ----------------
void sideInit() {
  pinMode(SIDE_L_PIN, INPUT);
  pinMode(SIDE_R_PIN, INPUT);
}

bool readSide(bool right) {
  if (SWAP_SIDE_SENSORS) right = !right;
  int v = digitalRead(right ? SIDE_R_PIN : SIDE_L_PIN);
  return SIDE_ACTIVE_HIGH ? (v == HIGH) : (v == LOW);
}

bool straightSeen() {
  return sensorValues[1] >= JUNC_HI || sensorValues[2] >= JUNC_HI || sensorValues[3] >= JUNC_HI;
}

bool anyMainLine() {
  for (int i = 0; i < 5; i++) if (sensorValues[i] >= JUNC_HI) return true;
  return false;
}

bool allMainBlack() {
  for (int i = 0; i < 5; i++) if (sensorValues[i] < BOX_HI) return false;
  return true;
}

void finishRun(const char* why) {
  setMotors(0, 0);
  Serial.printf(">>> DUNG: %s (so nga re=%u, routeIdx=%u)\n", why, juncCount, routeIdx);
  neopixelWrite(RGB_PIN, 40, 0, 0);
  currentState = ROBOT_STANDBY;
}

// Gọi mỗi vòng trong handleLineFollow(). true = đã dừng xe.
bool runStopCheck() {
  if (STOP_AFTER_MS && millis() - runStartMs >= STOP_AFTER_MS) { finishRun("het gio"); return true; }
  if (STOP_AFTER_JUNCTIONS && juncCount >= STOP_AFTER_JUNCTIONS) { finishRun("du so nga re"); return true; }
  if (userStopCheck && userStopCheck()) { finishRun("dieu kien nguoi dung"); return true; }
  return false;
}

// ---------------- 6. PHÁT HIỆN NGÃ RẼ ----------------
// Gọi mỗi vòng trong handleLineFollow(), SAU khối né vật cản, TRƯỚC followLine()
bool junctionDetect() {
  if (!JUNCTION_ENABLED) return false;
  bool l = readSide(false), r = readSide(true);

  if (!l && !r) {                                   // cả hai bên trống
    juncSinceActive = false;
    if (!juncClearActive) { juncClearSince = millis(); juncClearActive = true; }
    else if (millis() - juncClearSince >= JUNC_REARM_MS) juncArmed = true;
    return false;
  }
  juncClearActive = false;
  if (!juncArmed || millis() < juncCooldownUntil || fabs(lastError) > JUNC_MAX_ERR) {
    juncSinceActive = false;
    return false;
  }
  if (!juncSinceActive) { juncSince = millis(); juncSinceActive = true; }
  if (millis() - juncSince >= JUNC_CONFIRM_MS) {
    juncSinceActive = false;
    juncArmed = false;                              // khóa đến khi cả 2 bên trống
    return true;
  }
  return false;
}

// ---------------- 7. XOAY TẠI CHỖ ĐẾN KHI BẮT LẠI LINE ----------------
bool spinToLine(bool left) {
  bool h = false;
  setMotors(left ? -TURN_SPEED : TURN_SPEED, left ? TURN_SPEED : -TURN_SPEED);
  uint32_t t0 = millis();
  while (millis() - t0 < JUNC_TURN_MAX_MS) {        // pha 1
    if (userStopCheck && userStopCheck()) { setMotors(0, 0); return false; }
    readLinePosition(h);
    if (millis() - t0 >= JUNC_TURN_MIN_MS && sensorValues[2] < JUNC_HI) break;
  }
  uint8_t ok = 0;
  while (millis() - t0 < JUNC_TURN_MAX_MS) {        // pha 2
    if (userStopCheck && userStopCheck()) { setMotors(0, 0); return false; }
    readLinePosition(h);
    ok = (sensorValues[2] >= JUNC_HI) ? ok + 1 : 0;
    if (ok >= 2) { setMotors(0, 0); delay(30); return true; }
  }
  setMotors(0, 0);
  return false;
}

// ---------------- 8. XỬ LÝ NGÃ RẼ (state ROBOT_JUNCTION) ----------------
void handleJunction() {
  bool h = false;
  bool seenL = readSide(false), seenR = readSide(true);
  uint16_t creepSamples = 0;
  uint16_t boxHits = 0;

  brakeHard();
  setMotors(WALL_SPEED, WALL_SPEED);                // nhích thẳng, KHÔNG dùng PID (tránh bị kéo vào nhánh)
  uint32_t t0 = millis();
  while (millis() - t0 < JUNC_CREEP_MS) {
    readLinePosition(h);
    bool l = readSide(false), r = readSide(true);
    seenL |= l;
    seenR |= r;
    creepSamples++;
    if (l && r && allMainBlack()) boxHits++;
  }
  setMotors(0, 0);
  delay(40);
  readLinePosition(h);
  bool seenS = straightSeen();
  bool hasAnyLine = anyMainLine();

  // Ô đen đích: đạt >= 70% mẫu đen đặc cả 7 mắt trong pha nhích (chịu được sai lệch ở mép vào, không nhầm vạch ngang ngã tư)
  bool boxAll = (creepSamples > 0) && ((uint32_t)boxHits * 10 >= (uint32_t)creepSamples * 7);
  if (boxAll && STOP_ON_BLACK_BOX) { finishRun("o den dich"); return; }

  if (!seenL && !seenR) {                           // nhiễu thoáng qua
    juncCooldownUntil = millis() + JUNC_COOLDOWN_MS;
    currentState = ROBOT_LINE_FOLLOW;
    return;
  }

  juncCount++;
  bool corner = !hasAnyLine && (seenL != seenR);    // chỉ coi là cua gắt nếu cả 5 mắt chính đều rời line thẳng
  JuncAction act;
  if (corner)                    act = seenL ? J_LEFT : J_RIGHT;
  else if (routeIdx < routeLen)  act = route[routeIdx++];
  else                           act = STOP_AT_ROUTE_END ? J_STOP : (seenS ? J_STRAIGHT : J_STOP);

  bool ok = (act == J_STOP) || (act == J_STRAIGHT && (seenS || hasAnyLine)) ||
            (act == J_LEFT && seenL) || (act == J_RIGHT && seenR);
  if (!ok) act = (!ROUTE_MISMATCH_STOP && (seenS || hasAnyLine)) ? J_STRAIGHT : J_STOP;

  Serial.printf("JUNC #%u L=%d R=%d S=%d corner=%d -> act=%d (routeIdx=%u)\n",
                juncCount, seenL, seenR, seenS, corner, (int)act, routeIdx);

  if (act == J_STOP) { finishRun("route STOP / khong khop"); return; }

  if (act == J_STRAIGHT) {                          // đi thẳng qua vạch ngang
    setMotors(WALL_SPEED, WALL_SPEED);
    t0 = millis();
    while (millis() - t0 < JUNC_CLEAR_MAX_MS && (readSide(false) || readSide(true))) readLinePosition(h);
    lastLineDirection = 0;
  } else {
    bool left = (act == J_LEFT);
    if (!spinToLine(left)) { if (currentState != ROBOT_STANDBY) finishRun("khong bat lai duoc line sau khi re"); return; }
    lastLineDirection = left ? -1 : 1;
  }

  integral = 0;
  lastError = 0;
  wasLost = false;
  speedScale = 1.0f;
  juncCooldownUntil = millis() + JUNC_COOLDOWN_MS;
  currentState = ROBOT_LINE_FOLLOW;
}

// ---------------- 9. MẤT LINE (tùy chọn, gọi từ nhánh mất line của followLine) ----------------
// true = tìm lại được line; false = không tìm thấy (đã dừng xe nếu STOP_ON_LOST_MS > 0)
bool recoverLine() {
  bool h = false;
  uint32_t tLost = millis();
  uint32_t limit = STOP_ON_LOST_MS ? STOP_ON_LOST_MS : SEARCH_MAX_MS;

  int dir;                                          // chọn hướng: mắt bên > xu hướng error > lần cuối
  if (readSide(false) && !readSide(true))      dir = -1;
  else if (readSide(true) && !readSide(false)) dir = 1;
  else if (fabs(errTrend()) > 100)             dir = (errTrend() > 0) ? 1 : -1;
  else                                         dir = (lastLineDirection != 0) ? lastLineDirection : 1;

  uint32_t t0 = millis();
  // A. Vào cua gắt / chữ U: chạy thẳng đưa tâm xe vào giữa góc cua rồi xoay dứt khoát nhảy sang nhánh bên cạnh
  if (fabs(errTrend()) > 600.0f) {
    setMotors(U_CREEP_SPEED, U_CREEP_SPEED);
    t0 = millis();
    while (millis() - t0 < U_CREEP_MS) {
      if (userStopCheck && userStopCheck()) { setMotors(0, 0); return false; }
      delay(5);
    }

    setMotors(dir * U_SPIN_SPEED, -dir * U_SPIN_SPEED);
    t0 = millis();
    uint8_t ok = 0;
    while (millis() - t0 < U_SPIN_MAX_MS && millis() - tLost < limit) {
      if (userStopCheck && userStopCheck()) { setMotors(0, 0); return false; }
      readLinePosition(h);
      if (millis() - t0 >= U_SPIN_MIN_MS) {
        ok = (sensorValues[2] >= JUNC_HI) ? (ok + 1) : 0;
        if (ok >= 2) {
          delay(U_ALIGN_MS);                        // xoay thêm để thân xe quay đủ góc trước khi bật PID
          setMotors(0, 0);
          delay(40);
          juncCooldownUntil = millis() + 450;       // tránh mắt bên kích hoạt nhầm ngã rẽ ngay khi vừa nhảy nhánh
          return true;
        }
      }
    }
    dir = -dir;                                     // dự phòng nếu quá U_SPIN_MAX_MS vẫn chưa thấy line
  } else {
    // B. Đang chạy thẳng mà mất line (đứt vạch): đi thẳng vượt qua trước
    setMotors(WALL_SPEED + 20, WALL_SPEED + 20);
    while (millis() - t0 < GAP_STRAIGHT_MS) {
      if (userStopCheck && userStopCheck()) { setMotors(0, 0); return false; }
      readLinePosition(h);
      if (h) return true;
    }
  }

  int recSpeed = (TURN_SPEED > 140) ? 140 : TURN_SPEED;
  uint32_t span = 450;
  while (millis() - tLost < limit) {
    setMotors(dir * recSpeed, -dir * recSpeed);
    t0 = millis();
    while (millis() - t0 < span && millis() - tLost < limit) {
      if (userStopCheck && userStopCheck()) { setMotors(0, 0); return false; }
      readLinePosition(h);
      if (h) { setMotors(0, 0); delay(35); return true; }
    }
    dir = -dir;
    span *= 2;
  }
  if (STOP_ON_LOST_MS) finishRun("mat line");
  return false;                                     // caller tự xoay theo cách cũ
}

// Kiểm tra mắt bên khi lắp xong: gọi trong loop() hoặc nút nhấn, xem Serial
void sideSelfTest() {
  Serial.printf("SIDE L=%d R=%d | main %u %u %u %u %u\n", readSide(false), readSide(true),
                sensorValues[0], sensorValues[1], sensorValues[2], sensorValues[3], sensorValues[4]);
}