#pragma once

#include "shared_data.h"

// ================================================================
// WiFi AP & Web Dashboard (Core 0 only)
// ================================================================

// Initialize WiFi AP + AsyncWebServer + WebSocket (pinned to Core 0).
// Call from setup() after eventLoggerInit().
void wifi_debugInit();

// Broadcast latest telemetry to WebSocket clients (call from Core 1 loop, non-blocking)
void wifi_debugBroadcast(const TelemetrySnapshot& snap);

// --- Callbacks exposed by main.cpp (Core 1) for use by Core 0 web handlers ---
extern void nvsSaveParams();
extern void recalcDerivedParams();