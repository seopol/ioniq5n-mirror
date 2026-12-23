#include "../src/ap_ota.cpp"
void statusLedShowApMode() {}

void upload(HTTPUploadStatus status, size_t size = 0) {
  g_apOtaServer.data.status = status;
  g_apOtaServer.data.currentSize = size;
  handleFirmwareUpload();
}

int main(int argc, char **argv) {
  assert(argc == 2);
  const char *name = argv[1];
  if (!std::strcmp(name, "timer_create_fail")) {
    mockTimerCreateFail = true;
    assert(!apOtaBegin() && mockTaskCreates == 0);
  } else if (!std::strcmp(name, "task_create_fail")) {
    mockTaskFail = true;
    assert(!apOtaBegin() && mockTimer.deleted && g_requestWatchdog == nullptr);
    mockTaskFail = false;
    assert(apOtaBegin());
  } else {
    if (!std::strcmp(name, "clock_wrap")) mockNowMs = UINT32_MAX - 10000ULL;
    assert(apOtaBegin() && apOtaBegin() && mockTaskCreates == 1);
    if (!std::strcmp(name, "timer_start_fail")) {
      mockTimerStartFail = true;
      assert(!startApMode() && !isApModeActive());
      return 0;
    }
    assert(startApMode());
    const auto startedMs = mockNowMs;
    bool expectRestart = false;
    if (!std::strcmp(name, "stalled_request")) {
      expectRestart = true;
      // 첫 업로드 콜백 전에 요청 분석이 멈춘 상황을 재현한다.
      mockHandleClient = []() { mockAdvanceMs(AP_OTA_UPLOAD_IDLE_TIMEOUT_MS + 1000); };
    } else if (!std::strcmp(name, "stalled_upload") || !std::strcmp(name, "clock_wrap")) {
      expectRestart = true;
      mockHandleClient = []() {
        upload(UPLOAD_FILE_START); upload(UPLOAD_FILE_WRITE, 1436);
        mockAdvanceMs(AP_OTA_UPLOAD_IDLE_TIMEOUT_MS + 1000);
      };
    } else if (!std::strcmp(name, "empty_chunks")) {
      expectRestart = true;
      mockHandleClient = []() {
        upload(UPLOAD_FILE_START);
        for (unsigned i = 0; i < 4; ++i) { mockAdvanceMs(10000); upload(UPLOAD_FILE_WRITE); }
      };
    } else if (!std::strcmp(name, "total_timeout")) {
      expectRestart = true;
      mockHandleClient = []() {
        upload(UPLOAD_FILE_START);
        for (;;) { mockAdvanceMs(20000); upload(UPLOAD_FILE_WRITE, 1436); }
      };
    } else if (!std::strcmp(name, "progressing")) {
      mockHandleClient = []() {
        upload(UPLOAD_FILE_START);
        for (unsigned i = 0; i < 6; ++i) { mockAdvanceMs(20000); upload(UPLOAD_FILE_WRITE, 1436); }
        upload(UPLOAD_FILE_END);
      };
    } else if (!std::strcmp(name, "aborted")) {
      mockHandleClient = []() { upload(UPLOAD_FILE_START); upload(UPLOAD_FILE_ABORTED); };
    } else if (!std::strcmp(name, "write_fail")) {
      mockHandleClient = []() {
        upload(UPLOAD_FILE_START); Update.failWrite = true;
        upload(UPLOAD_FILE_WRITE, 1436); upload(UPLOAD_FILE_END);
      };
    } else if (!std::strcmp(name, "idle")) {
      mockHandleClient = nullptr;
    } else return 2;

    bool restarted = false;
    try { serviceApClient(); }
    catch (const std::runtime_error &e) { restarted = !std::strcmp(e.what(), "restart"); }
    assert(restarted == expectRestart);
    if (expectRestart) {
      const uint32_t limit = !std::strcmp(name, "total_timeout")
          ? AP_OTA_UPLOAD_TOTAL_TIMEOUT_MS : AP_OTA_UPLOAD_IDLE_TIMEOUT_MS;
      assert(mockNowMs - startedMs == limit);
    } else {
      assert(!g_requestActive);
      mockAdvanceMs(AP_OTA_UPLOAD_IDLE_TIMEOUT_MS * 2);
      if (!std::strcmp(name, "progressing")) {
        assert(g_lastFirmwareOk && !g_updateSessionStarted && g_lastFirmwareBytes == 6 * 1436);
        bool successRestart = false;
        try { handleFirmwareUpdate(); }
        catch (const std::runtime_error &) { successRestart = true; }
        assert(successRestart && mockResponseCode == 200);
      } else if (std::strcmp(name, "idle")) {
        assert(!g_lastFirmwareOk && !g_updateSessionStarted && Update.aborts > 0);
        handleFirmwareUpdate(); assert(mockResponseCode == 500);
        // 앞선 요청이 실패해도 다음 업로드는 성공해야 한다.
        Update.failWrite = false;
        upload(UPLOAD_FILE_START); upload(UPLOAD_FILE_WRITE, 1436); upload(UPLOAD_FILE_END);
        assert(g_lastFirmwareOk);
      }
    }
  }
  std::printf("PASS OTA %s\n", name);
}
