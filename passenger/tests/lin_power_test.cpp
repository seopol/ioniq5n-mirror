#include <cstdio>
#include <cstring>
#include <cstdlib>
#include "../src/lin_power.cpp"

void stopAfterPowerCut() {
    if (mockSlpLevel == 0) throw std::runtime_error("power cut reached");
}

int main(int argc, char **argv) {
    assert(argc == 2);
    const char *test = argv[1];
    if (!std::strcmp(test, "retry_without_monitor")) {
        const auto before = mockNowUs;
        linPowerWaitBeforeRestart();
        assert(mockNowUs == before);
    } else {
        if (!std::strncmp(test, "init_fail_", 10)) mockFailure = std::atoi(test + 10);
        if (!std::strcmp(test, "long_uptime")) mockNowUs = 5000000000000LL;
        const bool started = linPowerBegin();
        if (mockFailure) {
            assert(mockFailure >= 1 && mockFailure <= 11 && !started && powerTask == nullptr);
            if (mockFailure != 10) assert(mockSlpLevel == 1);
            assert(!mockCounterRunning);
            std::printf("PASS LIN %s\n", test);
            return 0;
        }
        assert(started && mockSlpLevel == 1 && mockCounterRunning);
        const int64_t bootUs = mockNowUs;
        assert(LIN_IDLE_TIMEOUT_US == 5000000 && CHECK_PERIOD_MS == 500);

        if (!std::strcmp(test, "idle_boundary") || !std::strcmp(test, "long_uptime")) {
            mockNowUs += LIN_IDLE_TIMEOUT_US - 1;
            assert(!requestSleepIfIdle());
            ++mockNowUs;
            assert(requestSleepIfIdle() && mockSlpLevel == 0);
            assert(!requestSleepIfIdle());
        } else if (!std::strcmp(test, "edge_extends")) {
            mockNowUs += LIN_IDLE_TIMEOUT_US - 100000;
            mockLinEdges(20);
            assert(recordLinActivity());
            const auto activityUs = mockNowUs;
            mockNowUs = bootUs + LIN_IDLE_TIMEOUT_US;
            assert(!requestSleepIfIdle());
            mockNowUs = activityUs + LIN_IDLE_TIMEOUT_US - 1;
            assert(!requestSleepIfIdle());
            ++mockNowUs;
            assert(requestSleepIfIdle() && mockCounterClears == 1);
        } else if (!std::strcmp(test, "pending_edge")) {
            mockNowUs += LIN_IDLE_TIMEOUT_US;
            mockBeforeCounterRead = []() { mockBeforeCounterRead = nullptr; mockLinEdges(); };
            assert(!requestSleepIfIdle() && mockSlpLevel == 1);
            mockNowUs += LIN_IDLE_TIMEOUT_US;
            assert(requestSleepIfIdle());
        } else if (!std::strcmp(test, "counter_wrap")) {
            mockLinEdges(32766);
            assert(recordLinActivity() && previousLinCount == 32766);
            mockNowUs += LIN_IDLE_TIMEOUT_US - 1;
            mockLinEdges();
            assert(mockLinCount == 0 && recordLinActivity() && lastActivityUs == mockNowUs);
            assert(!requestSleepIfIdle() && mockCounterClears == 1);
            mockNowUs += LIN_IDLE_TIMEOUT_US;
            assert(requestSleepIfIdle());
        } else if (!std::strcmp(test, "read_fail")) {
            mockNowUs += LIN_IDLE_TIMEOUT_US;
            mockCounterReadFails = true;
            assert(!recordLinActivity() && !requestSleepIfIdle() && mockSlpLevel == 1);
            mockCounterReadFails = false;
            assert(requestSleepIfIdle());
        } else if (!std::strcmp(test, "restart_fresh")) {
            mockLinEdges(100); assert(recordLinActivity());
            powerTask = nullptr; mockNowUs = 0;
            assert(linPowerBegin() && mockLinCount == 0 && lastActivityUs == 0);
            mockNowUs = LIN_IDLE_TIMEOUT_US - 1;
            assert(!requestSleepIfIdle());
            ++mockNowUs; assert(requestSleepIfIdle());
        } else if (!std::strcmp(test, "task_loop")) {
            mockDelayHook = stopAfterPowerCut;
            try { mockPowerTask(nullptr); assert(false); }
            catch (const std::runtime_error &) {
                assert(mockSlpLevel == 0 && mockLastSleepUs - bootUs == LIN_IDLE_TIMEOUT_US);
            }
        } else if (!std::strcmp(test, "task_activity")) {
            mockDelayHook = +[]() { mockLinEdges(100); };
            for (unsigned i = 0; i < 30; ++i) {
                assert(recordLinActivity());
                assert(!requestSleepIfIdle());
                vTaskDelay(CHECK_PERIOD_MS);
            }
            assert(recordLinActivity() && mockSlpLevel == 1 && mockCounterClears == 1);
            mockDelayHook = nullptr;
            mockNowUs += LIN_IDLE_TIMEOUT_US;
            assert(requestSleepIfIdle());
        } else if (!std::strcmp(test, "idempotent")) {
            mockNowUs += LIN_IDLE_TIMEOUT_US - 1;
            assert(linPowerBegin() && mockTaskCreations == 1 && mockCounterClears == 1);
            ++mockNowUs; assert(requestSleepIfIdle());
        } else if (!std::strcmp(test, "wake_while_powered")) {
            mockNowUs += LIN_IDLE_TIMEOUT_US; assert(requestSleepIfIdle());
            assert(!resumeIfWakeRequested());
            mockNowUs += 1000; mockRxdLevel = 0; mockLinEdges();
            assert(recordLinActivity());
            assert(resumeIfWakeRequested() && mockSlpLevel == 1);
            assert(!powerCutRequested && lastActivityUs == mockNowUs && !resumeIfWakeRequested());
            mockRxdLevel = 1;
            mockNowUs += LIN_IDLE_TIMEOUT_US - 1; assert(!requestSleepIfIdle());
            ++mockNowUs; assert(requestSleepIfIdle());
        } else if (!std::strcmp(test, "no_false_wake")) {
            mockNowUs += LIN_IDLE_TIMEOUT_US; assert(requestSleepIfIdle());
            mockLinEdges(); assert(recordLinActivity());
            assert(!resumeIfWakeRequested() && mockSlpLevel == 0);
        } else if (!std::strcmp(test, "retry_wait")) {
            mockDelayHook = []() { assert(requestSleepIfIdle()); };
            linPowerWaitBeforeRestart();
            assert(mockSlpLevel == 0 && mockNowUs - bootUs == LIN_IDLE_TIMEOUT_US + CHECK_PERIOD_MS * 1000);
        } else return 2;
    }
    std::printf("PASS LIN %s\n", test);
}
