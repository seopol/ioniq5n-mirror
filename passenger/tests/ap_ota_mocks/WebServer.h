#pragma once
#include <Arduino.h>
enum HTTPUploadStatus { UPLOAD_FILE_START, UPLOAD_FILE_WRITE, UPLOAD_FILE_END, UPLOAD_FILE_ABORTED };
constexpr int HTTP_GET = 0, HTTP_POST = 1;
struct HTTPUpload {
  HTTPUploadStatus status = UPLOAD_FILE_START;
  String filename = "firmware.bin";
  size_t currentSize = 0;
  uint8_t buf[1436]{};
};
inline void (*mockHandleClient)() = nullptr;
inline int mockResponseCode = 0;
class WebServer {
 public:
  explicit WebServer(uint16_t) {}
  HTTPUpload data;
  HTTPUpload &upload() { return data; }
  void handleClient() { if (mockHandleClient) mockHandleClient(); }
  void begin() {}
  void sendHeader(const char *, const char *, bool = false) {}
  void send(int code, const char *, const String &) { mockResponseCode = code; }
  void on(const char *, int, void (*)(), void (*)() = nullptr) {}
  void onNotFound(void (*)()) {}
};
