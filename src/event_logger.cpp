#include "event_logger.h"

// ================================================================
// Shared telemetry definitions (Core 1 writer, Core 0 reader)
// ================================================================
TelemetrySnapshot g_telemetry;
portMUX_TYPE g_telemetryMux = portMUX_INITIALIZER_UNLOCKED;

TelemetrySnapshot telemetryReadSnapshot() {
  TelemetrySnapshot snap;
  portENTER_CRITICAL(&g_telemetryMux);
  snap = g_telemetry;
  portEXIT_CRITICAL(&g_telemetryMux);
  return snap;
}

void telemetryWriteSnapshot(const TelemetrySnapshot& snap) {
  portENTER_CRITICAL(&g_telemetryMux);
  g_telemetry = snap;
  portEXIT_CRITICAL(&g_telemetryMux);
}

// ================================================================
// Pure RAM Ring Buffer (512 slots) — Core 1 writer, Core 0 reader
// ================================================================
static LogEntry g_ringBuffer[RING_BUFFER_SIZE];
static size_t g_ringWriteIdx = 0;
static size_t g_ringReadIdx = 0;
static size_t g_ringCount = 0;
static portMUX_TYPE g_ringMux = portMUX_INITIALIZER_UNLOCKED;

void eventLoggerPush(const LogEntry& entry) {
  portENTER_CRITICAL(&g_ringMux);
  g_ringBuffer[g_ringWriteIdx] = entry;
  g_ringWriteIdx = (g_ringWriteIdx + 1) % RING_BUFFER_SIZE;
  if (g_ringCount < RING_BUFFER_SIZE) {
    g_ringCount++;
  } else {
    g_ringReadIdx = (g_ringReadIdx + 1) % RING_BUFFER_SIZE;
  }
  portEXIT_CRITICAL(&g_ringMux);
}

// ================================================================
// Maneuver detection state (persists across observer calls)
// ================================================================
static uint32_t g_turnStartMs = 0;
static bool g_turnActive = false;
static uint32_t g_junctionStartMs = 0;
static bool g_junctionActive = false;
static uint32_t g_lastEventMs = 0;
static bool g_wasLineLost = false;
static bool g_wasAvoiding = false;
static uint8_t g_prevJuncCount = 0;
static RobotState g_prevState = ROBOT_CALIBRATING;
static DriveEvent g_latestEvent = EVENT_NONE;
static uint32_t g_eventSeq = 0;

static const uint16_t kLineThreshold = 300;
static const int32_t  kSharpTurnError = 1800;
static const uint32_t kTurnSustainMs = 80;
static const uint32_t kJunctionSustainMs = 40;
static const uint32_t kDebounceMs = 250;

static uint8_t countSensorsAbove(const uint16_t* sensors, uint16_t threshold) {
  uint8_t c = 0;
  for (int i = 0; i < 5; i++) if (sensors[i] > threshold) c++;
  return c;
}

static bool anySensorAbove(const uint16_t* sensors, uint16_t threshold) {
  for (int i = 0; i < 5; i++) if (sensors[i] > threshold) return true;
  return false;
}

static void pushEvent(uint32_t now, DriveEvent ev, const TelemetrySnapshot& snap) {
  LogEntry entry;
  entry.timestampMs = now;
  entry.event = ev;
  entry.error = snap.error;
  entry.pwmL = snap.pwmL;
  entry.pwmR = snap.pwmR;
  for (int i = 0; i < 5; i++) entry.sensors[i] = snap.sensors[i];
  entry.sideL = snap.sideL ? 1 : 0;
  entry.sideR = snap.sideR ? 1 : 0;
  entry.juncCount = snap.juncCount;
  eventLoggerPush(entry);
  g_lastEventMs = now;
  g_latestEvent = ev;
  g_eventSeq++;
}

void eventLoggerObserve(TelemetrySnapshot& snap) {
  const uint32_t now = snap.timestampMs;
  const uint16_t* sensors = snap.sensors;
  const int32_t error = snap.error;
  const RobotState state = snap.currentState;

  bool debounceOk = ((now - g_lastEventMs) >= kDebounceMs) || (g_lastEventMs == 0);

  // ---- JUNCTION COUNTED BY junction_route.h ----
  if (snap.juncCount > g_prevJuncCount) {
    g_prevJuncCount = snap.juncCount;
    pushEvent(now, EVENT_JUNC_DETECTED, snap);
  } else if (snap.juncCount < g_prevJuncCount) {
    // routeStart() reset juncCount ve 0
    g_prevJuncCount = snap.juncCount;
  }

  // ---- ROUTE STOP (LINE_FOLLOW -> STANDBY) ----
  if (g_prevState == ROBOT_LINE_FOLLOW && state == ROBOT_STANDBY) {
    pushEvent(now, EVENT_ROUTE_STOP, snap);
  }
  g_prevState = state;

  // ---- LINE_LOST ----
  bool hasLine = anySensorAbove(sensors, kLineThreshold);
  if (state == ROBOT_LINE_FOLLOW && !hasLine && !g_wasLineLost) {
    g_wasLineLost = true;
    if (debounceOk) pushEvent(now, EVENT_LINE_LOST, snap);
  } else if (hasLine && g_wasLineLost) {
    g_wasLineLost = false;
  }

  // ---- TURN_LEFT / TURN_RIGHT ----
  bool outerTriggered = (sensors[0] > kLineThreshold) || (sensors[4] > kLineThreshold);
  bool sharpTurn = (error > kSharpTurnError) || (error < -kSharpTurnError);
  bool turnCondition = (state == ROBOT_LINE_FOLLOW) && outerTriggered && sharpTurn;

  if (turnCondition && !g_turnActive) {
    g_turnActive = true;
    g_turnStartMs = now;
  }
  if (g_turnActive) {
    if (!turnCondition) {
      g_turnActive = false;
      g_turnStartMs = 0;
    } else if (now - g_turnStartMs >= kTurnSustainMs) {
      if (debounceOk) {
        DriveEvent ev = (sensors[0] > sensors[4]) ? EVENT_TURN_LEFT : EVENT_TURN_RIGHT;
        pushEvent(now, ev, snap);
      }
      g_turnActive = false;
      g_turnStartMs = 0;
    }
  }

  // ---- JUNCTION_T / CROSSROAD (main sensors + side sensors) ----
  uint8_t activeCount = countSensorsAbove(sensors, kLineThreshold);
  bool junctionCondition = (state == ROBOT_LINE_FOLLOW) && (activeCount >= 3 || snap.sideL || snap.sideR);

  if (junctionCondition && !g_junctionActive) {
    g_junctionActive = true;
    g_junctionStartMs = now;
  }
  if (g_junctionActive) {
    if (!junctionCondition) {
      g_junctionActive = false;
      g_junctionStartMs = 0;
    } else if (now - g_junctionStartMs >= kJunctionSustainMs) {
      if (debounceOk) {
        DriveEvent ev = (activeCount >= 4 || (snap.sideL && snap.sideR)) ? EVENT_CROSSROAD : EVENT_JUNCTION_T;
        pushEvent(now, ev, snap);
      }
      g_junctionActive = false;
      g_junctionStartMs = 0;
    }
  }

  // ---- AVOID_START / AVOID_END ----
  bool isAvoiding = (state == ROBOT_OBSTACLE_AVOID);
  if (isAvoiding && !g_wasAvoiding) {
    g_wasAvoiding = true;
    pushEvent(now, EVENT_AVOID_START, snap);
  } else if (!isAvoiding && g_wasAvoiding) {
    g_wasAvoiding = false;
    pushEvent(now, EVENT_AVOID_END, snap);
  }

  snap.lastEvent = g_latestEvent;
  snap.eventSeq = g_eventSeq;
}

size_t ringBufferCount() {
  portENTER_CRITICAL(&g_ringMux);
  size_t c = g_ringCount;
  portEXIT_CRITICAL(&g_ringMux);
  return c;
}

void ringBufferCopyEntries(LogEntry* out, size_t maxCount) {
  portENTER_CRITICAL(&g_ringMux);
  size_t n = (g_ringCount < maxCount) ? g_ringCount : maxCount;
  for (size_t i = 0; i < n; i++) {
    out[i] = g_ringBuffer[(g_ringReadIdx + i) % RING_BUFFER_SIZE];
  }
  portEXIT_CRITICAL(&g_ringMux);
}

void ringBufferClear() {
  portENTER_CRITICAL(&g_ringMux);
  g_ringWriteIdx = 0;
  g_ringReadIdx = 0;
  g_ringCount = 0;
  portEXIT_CRITICAL(&g_ringMux);
}

void eventLoggerInit() {
  // Ring buffer is statically allocated in RAM; nothing to mount.
}