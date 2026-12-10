#include "wifi_debug.h"
#include "web_ui.h"
#include "event_logger.h"
#include <WiFi.h>
#include <ESPAsyncWebServer.h>
#include <ArduinoJson.h>

// Extern variables & functions from main.cpp (khớp chính xác kiểu dữ liệu)
extern volatile float Kp, Ki, Kd;
extern volatile int BASE_SPEED;
extern volatile uint16_t LINE_THRESHOLD;
extern volatile int g_obstacleCm;
extern volatile RobotState currentState;

extern void recalcDerivedParams();
extern void nvsSaveParams();
extern void requestStateChange(RobotState newState);
extern void getRouteCStr(char* out, size_t maxLen);
extern void setRouteCStr(const char* s);

static AsyncWebServer server(80);
static AsyncWebSocket ws("/ws");
static TelemetrySnapshot latestSnap;
static portMUX_TYPE snapMux = portMUX_INITIALIZER_UNLOCKED;

void wifi_debugBroadcast(const TelemetrySnapshot& snap) {
    portENTER_CRITICAL(&snapMux);
    latestSnap = snap;
    portEXIT_CRITICAL(&snapMux);
}

static void wifiDebugTask(void* pvParameters) {
    (void)pvParameters;
    JsonDocument doc;
    char jsonBuf[384];

    for (;;) {
        ws.cleanupClients();

        if (ws.count() > 0) {
            TelemetrySnapshot snap;
            portENTER_CRITICAL(&snapMux);
            snap = latestSnap;
            portEXIT_CRITICAL(&snapMux);

            doc.clear();
            doc["ts"] = millis();
            doc["st"] = (int)snap.currentState;
            doc["err"] = snap.error;
            doc["pL"] = snap.pwmL;
            doc["pR"] = snap.pwmR;
            doc["dist"] = snap.distanceCm;
            doc["ev"] = (int)snap.lastEvent;
            doc["evSeq"] = snap.eventSeq;
            doc["sL"] = snap.sideL ? 1 : 0;
            doc["sR"] = snap.sideR ? 1 : 0;
            doc["jc"] = snap.juncCount;
            doc["ri"] = snap.routeIdx;
            doc["rl"] = snap.routeLen;
            doc["oh"] = snap.obsHits;
            doc["sc"] = snap.speedScale;
            JsonArray arr = doc["s"].to<JsonArray>();
            for (int i = 0; i < 5; i++) arr.add(snap.sensors[i]);

            size_t len = serializeJson(doc, jsonBuf, sizeof(jsonBuf));
            ws.textAll(jsonBuf, len);
        }
        vTaskDelay(pdMS_TO_TICKS(65)); // ~15Hz
    }
}

void wifi_debugInit() {
    WiFi.mode(WIFI_AP);
    WiFi.softAP("LineBot-S3", "12345678");
    WiFi.setSleep(false);
    Serial.print("WiFi AP started: IP=");
    Serial.println(WiFi.softAPIP());

    ws.onEvent([](AsyncWebSocket* /*server*/, AsyncWebSocketClient* client, AwsEventType type, void* /*arg*/, uint8_t* /*data*/, size_t /*len*/) {
        if (type == WS_EVT_CONNECT) Serial.printf("WS client #%lu connected\n", (unsigned long)client->id());
    });
    server.addHandler(&ws);

    server.on("/", HTTP_GET, [](AsyncWebServerRequest* req) {
        req->send(200, "text/html", INDEX_HTML);
    });

    server.on("/api/params", HTTP_GET, [](AsyncWebServerRequest* req) {
        JsonDocument doc;
        doc["Kp"] = Kp;
        doc["Ki"] = Ki;
        doc["Kd"] = Kd;
        doc["baseSpeed"] = BASE_SPEED;
        doc["obstacleCm"] = g_obstacleCm;
        doc["lineThreshold"] = LINE_THRESHOLD;
        char routeBuf[40];
        getRouteCStr(routeBuf, sizeof(routeBuf));
        doc["route"] = routeBuf;
        String out;
        serializeJson(doc, out);
        req->send(200, "application/json", out);
    });

    server.on("/api/params", HTTP_POST, [](AsyncWebServerRequest* req) {
        if (req->hasParam("Kp", true)) Kp = req->getParam("Kp", true)->value().toFloat();
        if (req->hasParam("Ki", true)) Ki = req->getParam("Ki", true)->value().toFloat();
        if (req->hasParam("Kd", true)) Kd = req->getParam("Kd", true)->value().toFloat();
        if (req->hasParam("baseSpeed", true)) BASE_SPEED = req->getParam("baseSpeed", true)->value().toInt();
        if (req->hasParam("obstacleCm", true)) g_obstacleCm = req->getParam("obstacleCm", true)->value().toInt();
        if (req->hasParam("lineThreshold", true)) LINE_THRESHOLD = (uint16_t)req->getParam("lineThreshold", true)->value().toInt();
        recalcDerivedParams();
        Serial.println("[Web] Parameters applied");
        req->send(200, "text/plain", "Applied to RAM");
    });

    server.on("/api/route", HTTP_POST, [](AsyncWebServerRequest* req) {
        if (req->hasParam("route", true)) {
            String r = req->getParam("route", true)->value();
            setRouteCStr(r.c_str());
            char routeBuf[40];
            getRouteCStr(routeBuf, sizeof(routeBuf));
            Serial.printf("[Web] Route set: %s\n", routeBuf);
            req->send(200, "text/plain", String("Route: ") + routeBuf);
        } else {
            req->send(400, "text/plain", "Missing route");
        }
    });

    server.on("/api/params/save", HTTP_POST, [](AsyncWebServerRequest* req) {
        nvsSaveParams();
        Serial.println("[Web] Parameters saved to NVS");
        req->send(200, "text/plain", "Saved to NVS");
    });

    server.on("/api/state", HTTP_POST, [](AsyncWebServerRequest* req) {
        if (req->hasParam("state", true)) {
            int st = req->getParam("state", true)->value().toInt();
            if (st >= ROBOT_STANDBY && st <= ROBOT_OBSTACLE_AVOID) {
                requestStateChange((RobotState)st);
                Serial.printf("[Web] State requested: %d\n", st);
            }
        }
        req->send(200, "text/plain", "OK");
    });

    server.on("/api/logs/download", HTTP_GET, [](AsyncWebServerRequest* req) {
        AsyncResponseStream* res = req->beginResponseStream("text/csv");
        res->addHeader("Content-Disposition", "attachment; filename=logs.csv");
        res->println("timestamp_ms,event,error,pwmL,pwmR,s0,s1,s2,s3,s4,sideL,sideR,juncCount");
        size_t count = ringBufferCount();
        if (count > 0) {
            LogEntry* buf = new LogEntry[count];
            ringBufferCopyEntries(buf, count);
            for (size_t i = 0; i < count; i++) {
                res->printf("%lu,%d,%ld,%ld,%ld,%u,%u,%u,%u,%u,%u,%u,%u\n",
                    (unsigned long)buf[i].timestampMs, (int)buf[i].event,
                    (long)buf[i].error, (long)buf[i].pwmL, (long)buf[i].pwmR,
                    buf[i].sensors[0], buf[i].sensors[1], buf[i].sensors[2],
                    buf[i].sensors[3], buf[i].sensors[4],
                    buf[i].sideL, buf[i].sideR, buf[i].juncCount);
            }
            delete[] buf;
        }
        req->send(res);
    });

    server.on("/api/logs/clear", HTTP_POST, [](AsyncWebServerRequest* req) {
        ringBufferClear();
        Serial.println("[Web] Logs cleared");
        req->send(200, "text/plain", "Cleared");
    });

    server.begin();
    xTaskCreatePinnedToCore(wifiDebugTask, "WiFiDebugTask", 4096, NULL, 1, NULL, 0);
}
