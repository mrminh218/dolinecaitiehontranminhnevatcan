#pragma once

#include "shared_data.h"

// ================================================================
// Event Logger — Non-Intrusive Observer & Pure RAM Ring Buffer Logger
// Runs observer on Core 1, all log data stays in RAM (no Flash).
// ================================================================

// Initialize the event logger. Call from setup() before loop().
void eventLoggerInit();

// Push a LogEntry into the RAM ring buffer (called from Core 1 observer).
// Non-blocking; safe to call from the control loop.
void eventLoggerPush(const LogEntry& entry);

// Observer: called at the end of each Core 1 control cycle.
// Reads telemetry, detects maneuvers (with debounce), pushes LogEntry(s)
// into the ring buffer. Does NOT mutate any control variables.
void eventLoggerObserve(const TelemetrySnapshot& snap);

// Ring buffer accessors (Core 0 reader, for HTTP log download)
size_t ringBufferCount();
void ringBufferCopyEntries(LogEntry* out, size_t maxCount);
void ringBufferClear();