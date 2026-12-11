#include "wifi_gamepad.h"

#include <Arduino.h>
#include <WiFi.h>
#include <esp_http_server.h>
#include <esp_wifi.h>
#include <lwip/sockets.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "freertos/FreeRTOS.h"
#include "freertos/portmacro.h"
#include "wifi_gamepad_ui.h"

namespace {

constexpr const char *AP_SSID = "BalanceBot";
constexpr const char *AP_PASS = "12345678";
constexpr int         AP_CHAN = 6;
constexpr int         AP_MAX_CLIENTS = 4;

// Automatic dead-man stop if WebSocket frames stop arriving while moving
constexpr uint32_t WS_CMD_TIMEOUT_MS = 350;
constexpr int      LOG_RING_SLOTS    = 8;

portMUX_TYPE gMux = portMUX_INITIALIZER_UNLOCKED;

struct GamepadState {
    float    normVel   = 0.0f; // [-1, +1]
    float    normYaw   = 0.0f; // [-1, +1] (+ = CCW left, - = CW right)
    uint32_t lastRxMs  = 0;
    bool     hasMotion = false;
};

GamepadState   gState;
httpd_handle_t gServer     = nullptr;
int            gActiveWsFd = -1;

// Static telemetry slot + queued flag for zero-alloc async WebSocket push on Core 0
char gTelJson[144]  = {0};
bool gTelWorkQueued = false;

// 8-slot lock-protected log ring buffer
char gLogRing[LOG_RING_SLOTS][144];
int  gLogHead  = 0;
int  gLogTail  = 0;
int  gLogCount = 0;

WifiParamGetFn    gOnParamGet    = nullptr;
WifiParamSetFn    gOnParamSet    = nullptr;
WifiParamActionFn gOnParamAction = nullptr;

// Static HTTP JSON scratch buffers (used exclusively by single-threaded Core 0 httpd task)
constexpr size_t API_BUF_SIZE = 4096;
char gApiReqBuf[API_BUF_SIZE];
char gApiRespBuf[API_BUF_SIZE];

static float clampfLocal(float x, float lo, float hi) {
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

static void queueLog(const char *msg) {
    portENTER_CRITICAL(&gMux);
    strncpy(gLogRing[gLogTail], msg, sizeof(gLogRing[0]) - 1);
    gLogRing[gLogTail][sizeof(gLogRing[0]) - 1] = '\0';
    gLogTail = (gLogTail + 1) % LOG_RING_SLOTS;
    if (gLogCount < LOG_RING_SLOTS) {
        ++gLogCount;
    } else {
        gLogHead = (gLogHead + 1) % LOG_RING_SLOTS;
    }
    portEXIT_CRITICAL(&gMux);
}

static void setMotionLocked(float v, float y) {
    v = clampfLocal(v, -1.0f, 1.0f);
    y = clampfLocal(y, -1.0f, 1.0f);
    gState.normVel   = v;
    gState.normYaw   = y;
    gState.lastRxMs  = millis();
    gState.hasMotion = (fabsf(v) > 1e-3f || fabsf(y) > 1e-3f);
}

static void clearMotionLocked() {
    gState.normVel   = 0.0f;
    gState.normYaw   = 0.0f;
    gState.hasMotion = false;
}

static esp_err_t indexGetHandler(httpd_req_t *req) {
    httpd_resp_set_type(req, "text/html; charset=utf-8");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store, no-cache, must-revalidate");
    return httpd_resp_send(req, kGamepadHtml, HTTPD_RESP_USE_STRLEN);
}

static bool recvBodyString(httpd_req_t *req, char *dst, size_t dstSize) {
    size_t total = req->content_len;
    if (total == 0 || total >= dstSize) return false;
    size_t got = 0;
    while (got < total) {
        int r = httpd_req_recv(req, dst + got, total - got);
        if (r == HTTPD_SOCK_ERR_TIMEOUT) continue;
        if (r <= 0) return false;
        got += (size_t)r;
    }
    dst[got] = '\0';
    return true;
}

static esp_err_t paramsGetHandler(httpd_req_t *req) {
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    if (!gOnParamGet) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "No param handler");
        return ESP_FAIL;
    }
    int n = gOnParamGet(gApiRespBuf, sizeof(gApiRespBuf));
    if (n <= 0) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Format error");
        return ESP_FAIL;
    }
    return httpd_resp_send(req, gApiRespBuf, n);
}

static esp_err_t paramsPostHandler(httpd_req_t *req) {
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    if (!gOnParamSet) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "No param handler");
        return ESP_FAIL;
    }
    if (!recvBodyString(req, gApiReqBuf, sizeof(gApiReqBuf))) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid body");
        return ESP_FAIL;
    }
    int n = gOnParamSet(gApiReqBuf, gApiRespBuf, sizeof(gApiRespBuf));
    if (n <= 0) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Rejected params");
        return ESP_FAIL;
    }
    return httpd_resp_send(req, gApiRespBuf, n);
}

static esp_err_t actionPostHandler(httpd_req_t *req) {
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    if (!gOnParamAction) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "No action handler");
        return ESP_FAIL;
    }
    if (!recvBodyString(req, gApiReqBuf, sizeof(gApiReqBuf))) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid body");
        return ESP_FAIL;
    }
    int n = gOnParamAction(gApiReqBuf, gApiRespBuf, sizeof(gApiRespBuf));
    if (n <= 0) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Unknown action");
        return ESP_FAIL;
    }
    return httpd_resp_send(req, gApiRespBuf, n);
}

static esp_err_t redirect404Handler(httpd_req_t *req, httpd_err_code_t err) {
    (void)err;
    httpd_resp_set_status(req, "302 Temporary Redirect");
    httpd_resp_set_hdr(req, "Location", "http://192.168.4.1/");
    return httpd_resp_send(req, nullptr, 0);
}

static void onSocketClose(httpd_handle_t hd, int sockfd) {
    (void)hd;
    bool wasActive = false;
    portENTER_CRITICAL(&gMux);
    if (sockfd == gActiveWsFd) {
        gActiveWsFd = -1;
        clearMotionLocked();
        wasActive = true;
    }
    portEXIT_CRITICAL(&gMux);

    if (wasActive) {
        queueLog(">>> [WIFI-PAD] Controller disconnected — STOP.");
    }
    close(sockfd);
}

static esp_err_t wsHandler(httpd_req_t *req) {
    int fd = httpd_req_to_sockfd(req);

    if (req->method == HTTP_GET) {
        // Initial WebSocket upgrade handshake: disable Nagle for <5 ms packet delivery
        int nodelay = 1;
        setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &nodelay, sizeof(nodelay));

        portENTER_CRITICAL(&gMux);
        gActiveWsFd = fd;
        clearMotionLocked();
        gState.lastRxMs = millis();
        portEXIT_CRITICAL(&gMux);

        queueLog(">>> [WIFI-PAD] Gamepad WebSocket connected!");
        return ESP_OK;
    }

    httpd_ws_frame_t pkt = {};
    pkt.type = HTTPD_WS_TYPE_TEXT;

    esp_err_t ret = httpd_ws_recv_frame(req, &pkt, 0);
    if (ret != ESP_OK) return ret;
    if (pkt.len == 0) return ESP_OK;
    if (pkt.len >= 120) return ESP_FAIL; // Reject oversized frames safely

    uint8_t buf[128];
    pkt.payload = buf;
    ret = httpd_ws_recv_frame(req, &pkt, pkt.len);
    if (ret != ESP_OK) return ret;
    buf[pkt.len] = '\0';

    if (pkt.type == HTTPD_WS_TYPE_CLOSE) {
        portENTER_CRITICAL(&gMux);
        if (fd == gActiveWsFd) {
            gActiveWsFd = -1;
            clearMotionLocked();
        }
        portEXIT_CRITICAL(&gMux);
        return ESP_OK;
    }

    if (pkt.type != HTTPD_WS_TYPE_TEXT) return ESP_OK;

    const char *s = reinterpret_cast<const char *>(buf);
    if (s[0] == 'C' && s[1] == ',') {
        float v = 0.0f, y = 0.0f;
        if (sscanf(s + 2, "%f,%f", &v, &y) == 2 && isfinite(v) && isfinite(y)) {
            portENTER_CRITICAL(&gMux);
            gActiveWsFd = fd;
            setMotionLocked(v, y);
            portEXIT_CRITICAL(&gMux);
        }
    } else if (s[0] == 'S') {
        portENTER_CRITICAL(&gMux);
        gActiveWsFd = fd;
        clearMotionLocked();
        gState.lastRxMs = millis();
        portEXIT_CRITICAL(&gMux);
        queueLog(">>> [WIFI-PAD] E-STOP / HOLD triggered.");
    } else if (s[0] == 'P' && s[1] == ',') {
        // Echo timestamp back immediately as K,<ts> for live RTT ping readout
        char pong[32];
        int n = snprintf(pong, sizeof(pong), "K,%s", s + 2);
        if (n > 0) {
            httpd_ws_frame_t reply = {};
            reply.final   = true;
            reply.type    = HTTPD_WS_TYPE_TEXT;
            reply.payload = reinterpret_cast<uint8_t *>(pong);
            reply.len     = (size_t)((n < (int)sizeof(pong)) ? n : (int)(sizeof(pong) - 1));
            httpd_ws_send_frame(req, &reply);
        }
        portENTER_CRITICAL(&gMux);
        if (gActiveWsFd < 0) gActiveWsFd = fd;
        portEXIT_CRITICAL(&gMux);
    }

    return ESP_OK;
}

static void sendTelemetryWork(void *arg) {
    (void)arg;
    char localJson[144];
    int  fd = -1;

    portENTER_CRITICAL(&gMux);
    fd = gActiveWsFd;
    strncpy(localJson, gTelJson, sizeof(localJson) - 1);
    localJson[sizeof(localJson) - 1] = '\0';
    gTelWorkQueued = false;
    portEXIT_CRITICAL(&gMux);

    if (!gServer || fd < 0) return;
    if (httpd_ws_get_fd_info(gServer, fd) != HTTPD_WS_CLIENT_WEBSOCKET) return;

    httpd_ws_frame_t frame = {};
    frame.final   = true;
    frame.type    = HTTPD_WS_TYPE_TEXT;
    frame.payload = reinterpret_cast<uint8_t *>(localJson);
    frame.len     = strlen(localJson);
    httpd_ws_send_frame_async(gServer, fd, &frame);
}

} // namespace

void wifiGamepadSetParamHooks(WifiParamGetFn onGet, WifiParamSetFn onSet, WifiParamActionFn onAction) {
    gOnParamGet    = onGet;
    gOnParamSet    = onSet;
    gOnParamAction = onAction;
}

bool wifiGamepadBegin() {
    WiFi.persistent(false);
    WiFi.mode(WIFI_AP);
    WiFi.softAPConfig(IPAddress(192, 168, 4, 1), IPAddress(192, 168, 4, 1), IPAddress(255, 255, 255, 0));
    if (!WiFi.softAP(AP_SSID, AP_PASS, AP_CHAN, 0 /* visible */, AP_MAX_CLIENTS)) {
        queueLog(">>> [WIFI-PAD] ERROR: WiFi SoftAP failed to start!");
        return false;
    }

    // Disable Wi-Fi modem sleep for minimum WebSocket jitter & <5 ms RTT
    esp_wifi_set_ps(WIFI_PS_NONE);

    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.core_id           = 0;     // Isolate HTTP/WS on Core 0 (controlTask owns Core 1)
    config.task_priority     = 4;
    config.stack_size        = 8192;
    config.max_uri_handlers  = 12;
    config.max_open_sockets  = 6;
    config.lru_purge_enable  = true;
    config.recv_wait_timeout = 3;
    config.send_wait_timeout = 3;
    config.close_fn          = onSocketClose;

    if (httpd_start(&gServer, &config) != ESP_OK) {
        queueLog(">>> [WIFI-PAD] ERROR: HTTP/WebSocket server failed to start!");
        return false;
    }

    httpd_uri_t indexUri = {};
    indexUri.uri     = "/";
    indexUri.method  = HTTP_GET;
    indexUri.handler = indexGetHandler;
    httpd_register_uri_handler(gServer, &indexUri);

    httpd_uri_t wsUri = {};
    wsUri.uri          = "/ws";
    wsUri.method       = HTTP_GET;
    wsUri.handler      = wsHandler;
    wsUri.is_websocket = true;
    httpd_register_uri_handler(gServer, &wsUri);

    httpd_uri_t paramsGetUri = {};
    paramsGetUri.uri     = "/api/params";
    paramsGetUri.method  = HTTP_GET;
    paramsGetUri.handler = paramsGetHandler;
    httpd_register_uri_handler(gServer, &paramsGetUri);

    httpd_uri_t paramsPostUri = {};
    paramsPostUri.uri     = "/api/params";
    paramsPostUri.method  = HTTP_POST;
    paramsPostUri.handler = paramsPostHandler;
    httpd_register_uri_handler(gServer, &paramsPostUri);

    httpd_uri_t actionPostUri = {};
    actionPostUri.uri     = "/api/action";
    actionPostUri.method  = HTTP_POST;
    actionPostUri.handler = actionPostHandler;
    httpd_register_uri_handler(gServer, &actionPostUri);

    httpd_register_err_handler(gServer, HTTPD_404_NOT_FOUND, redirect404Handler);

    char msg[144];
    snprintf(msg, sizeof(msg),
             ">>> [WIFI-PAD] AP '%s' (pass: %s) ready -> open http://192.168.4.1",
             AP_SSID, AP_PASS);
    queueLog(msg);
    return true;
}

bool wifiGamepadIsConnected() {
    portENTER_CRITICAL(&gMux);
    bool c = (gActiveWsFd >= 0);
    portEXIT_CRITICAL(&gMux);
    return c;
}

bool wifiGamepadGetCmd(float maxSpeedMps, float maxYawRads, float &velOut, float &yawOut) {
    uint32_t now = millis();
    portENTER_CRITICAL(&gMux);
    bool connected = (gActiveWsFd >= 0);
    if (!connected || (gState.hasMotion && (uint32_t)(now - gState.lastRxMs) > WS_CMD_TIMEOUT_MS)) {
        clearMotionLocked();
    }
    float v = gState.normVel;
    float y = gState.normYaw;
    portEXIT_CRITICAL(&gMux);

    velOut = v * maxSpeedMps;
    yawOut = y * maxYawRads;
    return connected;
}

void wifiGamepadPushTelemetry(float thetaDeg, float posM, float velMps, float yawDeg,
                              float uBalV, float vBattV, bool balancing, bool lowBatt) {
    if (!gServer) return;

    char buf[144];
    int n = snprintf(buf, sizeof(buf),
                     "{\"th\":%.2f,\"p\":%.3f,\"v\":%.2f,\"y\":%.1f,\"u\":%.2f,\"vb\":%.2f,\"bal\":%d,\"lb\":%d}",
                     thetaDeg, posM, velMps, yawDeg, uBalV, vBattV,
                     balancing ? 1 : 0, lowBatt ? 1 : 0);
    if (n <= 0) return;

    bool shouldQueue = false;
    portENTER_CRITICAL(&gMux);
    if (gActiveWsFd >= 0) {
        strncpy(gTelJson, buf, sizeof(gTelJson) - 1);
        gTelJson[sizeof(gTelJson) - 1] = '\0';
        if (!gTelWorkQueued) {
            gTelWorkQueued = true;
            shouldQueue = true;
        }
    }
    portEXIT_CRITICAL(&gMux);

    if (shouldQueue && httpd_queue_work(gServer, sendTelemetryWork, nullptr) != ESP_OK) {
        portENTER_CRITICAL(&gMux);
        gTelWorkQueued = false;
        portEXIT_CRITICAL(&gMux);
    }
}

bool wifiGamepadPopLog(char *buf, size_t bufLen) {
    if (!buf || bufLen == 0) return false;
    bool has = false;
    portENTER_CRITICAL(&gMux);
    if (gLogCount > 0) {
        strncpy(buf, gLogRing[gLogHead], bufLen - 1);
        buf[bufLen - 1] = '\0';
        gLogHead = (gLogHead + 1) % LOG_RING_SLOTS;
        --gLogCount;
        has = true;
    }
    portEXIT_CRITICAL(&gMux);
    return has;
}
