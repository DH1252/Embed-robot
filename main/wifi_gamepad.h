#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

// Starts the dedicated Wi-Fi SoftAP ("BalanceBot" / "12345678" at http://192.168.4.1)
// and ESP-IDF WebSocket HTTP server pinned to Core 0 (zero Core 1 control jitter).
bool wifiGamepadBegin();

// Returns true when a WebSocket gamepad browser client is currently connected.
bool wifiGamepadIsConnected();

// Reads the latest WebSocket gamepad command (with automatic 350 ms dead-man watchdog).
// Returns true if a client is connected (even when velOut=0, yawOut=0).
bool wifiGamepadGetCmd(float maxSpeedMps, float maxYawRads, float &velOut, float &yawOut);

// Asynchronously pushes compact JSON telemetry over WebSocket to the connected gamepad HUD.
void wifiGamepadPushTelemetry(float thetaDeg, float posM, float velMps, float yawDeg,
                              float uBalV, float vBattV, bool balancing, bool lowBatt);

// Pops the next pending status log line from the internal ring buffer.
bool wifiGamepadPopLog(char *buf, size_t bufLen);
