#pragma once

#include "shared_data.h"

// ================================================================
// Event Logger — Non-Intrusive Observer & Pure RAM Ring Buffer Logger
// Runs observer on Core 1, all log data stays in RAM (no Flash).
// ================================================================

void eventLoggerInit();
void eventLoggerPush(const LogEntry& entry);

// Observer: called at the end of each Core 1 control cycle.
// Updates snap.lastEvent and snap.eventSeq when a new maneuver/junction occurs.
void eventLoggerObserve(TelemetrySnapshot& snap);

// Ring buffer accessors (Core 0 reader, for HTTP log download)
size_t ringBufferCount();
void ringBufferCopyEntries(LogEntry* out, size_t maxCount);
void ringBufferClear();