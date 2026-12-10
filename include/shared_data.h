#pragma once

#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include <freertos/portmacro.h>
#include <cstdint>

// ================================================================
// Shared States & Thread-Safe Telemetry (Core 1 <-> Core 0)
// ================================================================

// Robot states matching physical LED/button states
enum RobotState {
  ROBOT_STANDBY = 0,        // LED yellow: waiting for button
  ROBOT_CALIBRATING = 1,    // LED blue: calibrating sensors
  ROBOT_LINE_FOLLOW = 2,    // LED green: line following
  ROBOT_OBSTACLE_AVOID = 3  // LED magenta: obstacle avoidance
};

// Drive events detected by the event logger observer
enum DriveEvent {
  EVENT_NONE = 0,
  EVENT_TURN_LEFT,
  EVENT_TURN_RIGHT,
  EVENT_JUNCTION_T,
  EVENT_CROSSROAD,
  EVENT_LINE_LOST,
  EVENT_AVOID_START,
  EVENT_AVOID_END
};

// Thread-safe telemetry snapshot for Core 1 -> Core 0 sharing.
// All fields written by Core 1 inside a portMUX critical section (< 2us).
struct TelemetrySnapshot {
  uint16_t sensors[5] = {0, 0, 0, 0, 0};   // normalized QTR-5RC values [0..1000]
  int32_t error = 0;                        // PID error
  int32_t pwmL = 0;                         // left motor PWM
  int32_t pwmR = 0;                         // right motor PWM
  float distanceCm = 999.0f;                // ultrasonic distance (cm)
  RobotState currentState = ROBOT_STANDBY;
  DriveEvent lastEvent = EVENT_NONE;
  uint32_t timestampMs = 0;
};

// Log entry pushed into the RAM ring buffer, flushed to LittleFS by Core 0.
struct LogEntry {
  uint32_t timestampMs = 0;
  DriveEvent event = EVENT_NONE;
  int32_t error = 0;
  int32_t pwmL = 0;
  int32_t pwmR = 0;
  uint16_t sensors[5] = {0, 0, 0, 0, 0};
};

// Ring buffer capacity (fixed size, in RAM — 512 entries ~ 10KB)
const size_t RING_BUFFER_SIZE = 512;

// Max log entries retained (no flash rotation needed — pure RAM)
const size_t MAX_LOG_ENTRIES = 512;

// Flush interval kept for API compatibility (no-op in pure RAM mode)
const uint32_t FLUSH_INTERVAL_MS = 500;

// Shared telemetry (written by Core 1, read by Core 0)
extern TelemetrySnapshot g_telemetry;
extern portMUX_TYPE g_telemetryMux;

// Read a consistent telemetry snapshot (safe for Core 0 callers)
TelemetrySnapshot telemetryReadSnapshot();

// Write a consistent telemetry snapshot (safe for Core 1 callers)
void telemetryWriteSnapshot(const TelemetrySnapshot& snap);

// Ring buffer accessors (Core 1 writer, Core 0 reader)
size_t ringBufferCount();
void ringBufferCopyEntries(LogEntry* out, size_t maxCount);
void ringBufferClear();