#pragma once
#include <Arduino.h>
enum WStype_t { WStype_CONNECTED, WStype_DISCONNECTED, WStype_TEXT, WStype_BIN, WStype_ERROR };
struct WebSocketsClient {
  typedef void (*Handler)(WStype_t, uint8_t *, size_t);
  void begin(const char *, int, const char *) {}
  void onEvent(Handler h);
  void setReconnectInterval(int) {}
  void enableHeartbeat(int, int, int) {}
  void loop();
  void sendTXT(String &s);
  void sendBIN(uint8_t *, size_t) {}
};
