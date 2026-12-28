#pragma once
#include <Arduino.h>
enum { WIFI_STA, WL_CONNECTED };
struct HostIP { String toString() { return "127.0.0.1"; } };
struct HostWiFi {
  void mode(int) {}
  void begin(const char *, const char *) {}
  int status() { return WL_CONNECTED; }
  HostIP localIP() { return {}; }
};
extern HostWiFi WiFi;
