// Exercise production CAN lifecycle code. GPIO models the pad latch independently
// from the output source; real host threads wait on live RX/alert resources.
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <deque>
#include <exception>
#include <functional>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>
#include "../../src/communication/can_bus.cpp"

#define CHECK(x) do { if (!(x)) throw std::runtime_error(#x); } while (0)
namespace {
struct EndTask {};
struct Restart {};
struct Task {
  void (*entry)(void *) = nullptr;
  unsigned notifications = 0;
  bool deleted = false;
};
struct Hardware {
  std::mutex mux;
  std::condition_variable cv;
  std::atomic<uint32_t> ms{1000};
  shutdown_handler_t shutdown = nullptr;
  unsigned registrations = 0, installs = 0, starts = 0, stops = 0, uninstalls = 0;
  unsigned submissions = 0, recoveries = 0, deletes = 0, parked = 0;
  unsigned holdEnables = 0, releases = 0, lowGlitches = 0;
  unsigned taskAttempts = 0, failTask = 0;
  int registrationError = 0, holdError = 0, releaseError = 0, installError = 0, startError = 0;
  bool latchHigh = false, output = false, twaiSource = false, twaiHigh = false;
  bool held = false, padHigh = false, ready = false, installed = false, resourcesAlive = false;
  bool rxWaiting = false, alertWaiting = false, endTasks = false;
  int state = TWAI_STATE_STOPPED;
  bool txPending = false;
  uint32_t alerts = 0;
  std::deque<twai_message_t> rx;
  std::vector<std::unique_ptr<Task>> tasks;
  std::function<void()> submitHook;
  std::function<void()> delayHook;
  std::exception_ptr threadError;
} hw;
thread_local Task *currentTask = nullptr;

void updatePad() {
  if (!hw.held) hw.padHigh = hw.output && (hw.twaiSource ? hw.twaiHigh : hw.latchHigh);
}

void boot() {
  CHECK(canBusPrepareTxPin());
  CHECK(hw.held && hw.padHigh && hw.registrations == 1);
  CHECK(canBusBegin());
  CHECK(hw.installed && hw.resourcesAlive && hw.state == TWAI_STATE_RUNNING);
  CHECK(!hw.held && hw.padHigh && hw.twaiSource && hw.lowGlitches == 0);
  CHECK(hw.tasks.size() == 2);
  const auto holds = hw.holdEnables;
  CHECK(canBusPrepareTxPin() && canBusBegin());
  CHECK(hw.installs == 1 && hw.registrations == 1 && hw.holdEnables == holds);
}

void shutdownByRestart() {
  try { esp_restart(); }
  catch (const Restart &) { return; }
  CHECK(false);
}

void assertProtected() {
  CHECK(hw.held && hw.padHigh && !hw.twaiSource);
  CHECK(restartRequested());
  const auto submissions = hw.submissions;
  CHECK(canBusTransmit(twai_message_t{}) == ESP_ERR_INVALID_STATE);
  CHECK(hw.submissions == submissions && !canBusBegin());
}

class ReceiveThreads {
 public:
  ReceiveThreads() {
    for (const auto &task : hw.tasks) {
      threads_.emplace_back([task = task.get()] {
        currentTask = task;
        try { task->entry(nullptr); }
        catch (const EndTask &) {}
        catch (...) {
          std::lock_guard<std::mutex> lock(hw.mux);
          hw.threadError = std::current_exception();
          hw.cv.notify_all();
        }
      });
    }
  }
  ~ReceiveThreads() {
    {
      std::lock_guard<std::mutex> lock(hw.mux);
      hw.endTasks = true;
    }
    hw.cv.notify_all();
    for (auto &thread : threads_) thread.join();
  }
  void waitBlocked() {
    std::unique_lock<std::mutex> lock(hw.mux);
    CHECK(hw.cv.wait_for(lock, std::chrono::seconds(2), [] { return hw.rxWaiting && hw.alertWaiting; }));
  }
  void wakeAfterShutdown() {
    std::unique_lock<std::mutex> lock(hw.mux);
    twai_message_t frame{};
    frame.identifier = CAN_ID_MIRROR_STD;
    frame.data_length_code = 8;
    frame.data[3] = MIRROR_COMMAND_LEFT_UP;
    hw.rx.push_back(frame);
    hw.alerts = TWAI_ALERT_BUS_RECOVERED;
    hw.cv.notify_all();
    CHECK(hw.cv.wait_for(lock, std::chrono::seconds(2), [] { return hw.parked == 2 || hw.threadError; }));
    if (hw.threadError) std::rethrow_exception(hw.threadError);
    CHECK(hw.starts == 1 && hw.recoveries == 0);
  }
  void normalTraffic() {
    std::unique_lock<std::mutex> lock(hw.mux);
    twai_message_t frame{};
    frame.identifier = CAN_ID_MIRROR_STD;
    frame.data_length_code = 8;
    frame.data[3] = MIRROR_SWITCH_DRIVER_AUTO;
    hw.rx.push_back(frame);
    frame.extd = true;
    frame.identifier = CAN_ID_GEAR_EXT;
    frame.data[0] = GEAR_STATE_REVERSE;
    hw.rx.push_back(frame);
    hw.cv.notify_all();
    CHECK(hw.cv.wait_for(lock, std::chrono::seconds(2), [] {
      const auto s = canBusGetSnapshot();
      return s.mirrorRxCount == 1 && s.gearRxCount == 1 && hw.rxWaiting;
    }));
    const auto s = canBusGetSnapshot();
    CHECK(s.mirrorSwitchValid && s.gearValid && s.gearState == GEAR_STATE_REVERSE);
    hw.state = TWAI_STATE_BUS_OFF;
    hw.alerts = TWAI_ALERT_BUS_OFF;
    hw.cv.notify_all();
    CHECK(hw.cv.wait_for(lock, std::chrono::seconds(2), [] { return hw.recoveries == 1 && hw.alertWaiting; }));
    const auto off = canBusGetSnapshot().recovery;
    CHECK(off.epoch == 1 && off.offline && off.finishedEpoch == 0);
    hw.state = TWAI_STATE_STOPPED;
    hw.alerts = TWAI_ALERT_BUS_RECOVERED;
    hw.cv.notify_all();
    CHECK(hw.cv.wait_for(lock, std::chrono::seconds(2), [] { return hw.starts == 2 && hw.alertWaiting; }));
    CHECK(hw.state == TWAI_STATE_RUNNING && !hw.held && hw.padHigh);
    const auto restored = canBusGetSnapshot().recovery;
    CHECK(!restored.offline && restored.finishedEpoch == off.epoch && restored.result == ESP_OK);
  }
 private:
  std::vector<std::thread> threads_;
};
}  // namespace

uint32_t millis() { return hw.ms.load(); }
void vTaskDelay(TickType_t ticks) {
  hw.ms.fetch_add(ticks);
  if (hw.delayHook) hw.delayHook();
}
void vTaskSuspend(TaskHandle_t handle) {
  CHECK(handle == nullptr);
  {
    std::lock_guard<std::mutex> lock(hw.mux);
    ++hw.parked;
  }
  hw.cv.notify_all();
  throw EndTask{};
}
void vTaskDelete(TaskHandle_t handle) {
  std::lock_guard<std::mutex> lock(hw.mux);
  auto *task = static_cast<Task *>(handle);
  // Only startup failures may delete tasks, before notifications release them.
  CHECK(task && task->notifications == 0 && !hw.rxWaiting && !hw.alertWaiting);
  task->deleted = true;
  ++hw.deletes;
}
uint32_t ulTaskNotifyTake(int, TickType_t wait) {
  std::lock_guard<std::mutex> lock(hw.mux);
  CHECK(currentTask && currentTask->notifications && wait == portMAX_DELAY);
  return currentTask->notifications--;
}
void xTaskNotifyGive(TaskHandle_t handle) {
  std::lock_guard<std::mutex> lock(hw.mux);
  CHECK(hw.state == TWAI_STATE_RUNNING && !hw.held && hw.padHigh);
  ++static_cast<Task *>(handle)->notifications;
}
BaseType_t xTaskCreatePinnedToCore(void (*entry)(void *), const char *, uint32_t,
                                 void *, UBaseType_t, TaskHandle_t *handle, BaseType_t) {
  std::lock_guard<std::mutex> lock(hw.mux);
  if (++hw.taskAttempts == hw.failTask) return pdFALSE;
  hw.tasks.emplace_back(new Task{});
  hw.tasks.back()->entry = entry;
  *handle = hw.tasks.back().get();
  return pdPASS;
}
esp_err_t gpio_set_level(gpio_num_t pin, uint32_t level) {
  std::lock_guard<std::mutex> lock(hw.mux);
  CHECK(pin == CAN_TX_PIN && level == 1);
  hw.latchHigh = true;
  updatePad();
  return ESP_OK;
}
esp_err_t gpio_set_direction(gpio_num_t pin, int mode) {
  std::lock_guard<std::mutex> lock(hw.mux);
  CHECK(pin == CAN_TX_PIN && mode == GPIO_MODE_OUTPUT && hw.latchHigh);
  hw.output = true;
  hw.twaiSource = false;
  updatePad();
  return ESP_OK;
}
esp_err_t gpio_hold_en(gpio_num_t pin) {
  std::lock_guard<std::mutex> lock(hw.mux);
  CHECK(pin == CAN_TX_PIN && hw.padHigh);
  ++hw.holdEnables;
  if (hw.holdError) return hw.holdError;
  hw.held = true;
  return ESP_OK;
}
esp_err_t gpio_hold_dis(gpio_num_t pin) {
  std::lock_guard<std::mutex> lock(hw.mux);
  CHECK(pin == CAN_TX_PIN && hw.ready && hw.state == TWAI_STATE_RUNNING && hw.twaiHigh);
  if (hw.releaseError) return hw.releaseError;
  hw.held = false;
  updatePad();
  ++hw.releases;
  return ESP_OK;
}
esp_err_t esp_register_shutdown_handler(shutdown_handler_t handler) {
  ++hw.registrations;
  if (hw.registrationError) return hw.registrationError;
  hw.shutdown = handler;
  return ESP_OK;
}
[[noreturn]] void esp_restart() {
  CHECK(hw.shutdown);
  hw.shutdown();
  throw Restart{};
}
esp_err_t twai_driver_install(const twai_general_config_t *, const twai_timing_config_t *, const twai_filter_config_t *) {
  std::lock_guard<std::mutex> lock(hw.mux);
  ++hw.installs;
  // Model matrix routing before peripheral reset/init, as in IDF 4.4.7.
  hw.twaiSource = true;
  hw.twaiHigh = false;
  updatePad();
  if (!hw.padHigh) ++hw.lowGlitches;
  if (hw.installError) return hw.installError;
  hw.installed = hw.resourcesAlive = hw.ready = true;
  hw.state = TWAI_STATE_STOPPED;
  hw.twaiHigh = true;
  updatePad();
  return ESP_OK;
}
esp_err_t twai_driver_uninstall() {
  std::lock_guard<std::mutex> lock(hw.mux);
  CHECK(!hw.rxWaiting && !hw.alertWaiting);
  for (const auto &task : hw.tasks) CHECK(task->deleted);
  hw.installed = hw.resourcesAlive = false;
  ++hw.uninstalls;
  return ESP_OK;
}
esp_err_t twai_start() {
  std::lock_guard<std::mutex> lock(hw.mux);
  CHECK(hw.installed);
  ++hw.starts;
  if (hw.startError) return hw.startError;
  hw.state = TWAI_STATE_RUNNING;
  hw.twaiHigh = true;
  updatePad();
  return ESP_OK;
}
esp_err_t twai_stop() {
  std::lock_guard<std::mutex> lock(hw.mux);
  CHECK(hw.installed && hw.resourcesAlive);
  ++hw.stops;
  if (hw.state != TWAI_STATE_RUNNING) return ESP_ERR_INVALID_STATE;
  hw.state = TWAI_STATE_STOPPED;
  hw.txPending = false;
  hw.twaiHigh = true;
  updatePad();
  return ESP_OK;
}
esp_err_t twai_initiate_recovery() {
  std::lock_guard<std::mutex> lock(hw.mux);
  ++hw.recoveries;
  hw.state = TWAI_STATE_RECOVERING;
  return ESP_OK;
}
esp_err_t twai_receive(twai_message_t *frame, TickType_t wait) {
  std::unique_lock<std::mutex> lock(hw.mux);
  CHECK(hw.resourcesAlive && wait == portMAX_DELAY);
  hw.rxWaiting = true;
  hw.cv.notify_all();
  hw.cv.wait(lock, [] { return hw.endTasks || !hw.rx.empty(); });
  hw.rxWaiting = false;
  if (hw.endTasks) throw EndTask{};
  CHECK(hw.resourcesAlive);
  *frame = hw.rx.front();
  hw.rx.pop_front();
  return ESP_OK;
}
esp_err_t twai_read_alerts(uint32_t *alerts, TickType_t wait) {
  std::unique_lock<std::mutex> lock(hw.mux);
  CHECK(hw.resourcesAlive && wait == portMAX_DELAY);
  hw.alertWaiting = true;
  hw.cv.notify_all();
  hw.cv.wait(lock, [] { return hw.endTasks || hw.alerts; });
  hw.alertWaiting = false;
  if (hw.endTasks) throw EndTask{};
  CHECK(hw.resourcesAlive);
  *alerts = hw.alerts;
  hw.alerts = 0;
  return ESP_OK;
}
esp_err_t twai_transmit(const twai_message_t *, TickType_t) {
  std::function<void()> hook;
  {
    std::lock_guard<std::mutex> lock(hw.mux);
    CHECK(hw.installed && hw.state == TWAI_STATE_RUNNING);
    ++hw.submissions;
    hook = hw.submitHook;
    if (hook) hw.txPending = true;
  }
  if (hook) hook();
  return ESP_OK;
}
esp_err_t twai_get_status_info(twai_status_info_t *s) {
  std::lock_guard<std::mutex> lock(hw.mux);
  CHECK(hw.installed && hw.resourcesAlive);
  s->state = hw.state;
  s->msgs_to_tx = hw.txPending ? 1 : 0;
  s->tx_failed_count = 0;
  return ESP_OK;
}

int main(int argc, char **argv) {
  try {
    CHECK(argc == 2);
    const std::string name = argv[1];
    if (name == "registration_failure" || name == "hold_failure") {
      if (name == "registration_failure") hw.registrationError = ESP_FAIL;
      else hw.holdError = ESP_FAIL;
      CHECK(!canBusPrepareTxPin() && hw.padHigh && hw.installs == 0);
    } else if (name == "before_driver") {
      CHECK(canBusPrepareTxPin());
      shutdownByRestart();
      assertProtected();
      CHECK(hw.stops == 0 && hw.uninstalls == 0 && hw.deletes == 0);
    } else if (name == "install_failure" || name == "rx_create_failure" ||
               name == "alert_create_failure" || name == "start_failure" || name == "release_failure") {
      if (name == "install_failure") hw.installError = ESP_FAIL;
      if (name == "rx_create_failure") hw.failTask = 1;
      if (name == "alert_create_failure") hw.failTask = 2;
      if (name == "start_failure") hw.startError = ESP_FAIL;
      if (name == "release_failure") hw.releaseError = ESP_FAIL;
      CHECK(!canBusBegin());
      CHECK(hw.held && hw.padHigh && !g_canReady && hw.lowGlitches == 0);
      for (const auto &task : hw.tasks) CHECK(task->deleted && task->notifications == 0);
      CHECK(!hw.installed && !hw.resourcesAlive);
      const auto stops = hw.stops;
      shutdownByRestart();
      assertProtected();
      CHECK(hw.stops == stops);
    } else {
      boot();
      if (name == "normal") {
        CHECK(canBusTransmit(twai_message_t{}) == ESP_OK && hw.submissions == 1);
      } else if (name == "normal_traffic") {
        ReceiveThreads threads;
        threads.waitBlocked();
        threads.normalTraffic();
        shutdownByRestart();
        assertProtected();
        CHECK(hw.uninstalls == 0 && hw.deletes == 0);
      } else if (name == "blocked_receivers") {
        ReceiveThreads threads;
        threads.waitBlocked();
        shutdownByRestart();
        assertProtected();
        CHECK(hw.resourcesAlive && hw.rxWaiting && hw.alertWaiting);
        CHECK(hw.uninstalls == 0 && hw.deletes == 0);
        threads.wakeAfterShutdown();
        CHECK(canBusGetSnapshot().mirrorRxCount == 0);
      } else if (name == "inflight" || name == "inflight_wrap") {
        if (name == "inflight_wrap") hw.ms = UINT32_MAX - 10;
        const auto started = millis();
        // Restart preempts an operation before it can unwind its lease. The
        // bounded fallback must still protect TX without freeing its resources.
        hw.submitHook = [] { hw.shutdown(); };
        CHECK(canBusTransmit(twai_message_t{}) == ESP_FAIL);
        CHECK(millis() - started == CAN_RESTART_DRAIN_TIMEOUT_MS);
        CHECK(g_activeCanOperations == 0 && hw.resourcesAlive);
        assertProtected();
      } else if (name == "concurrent_tx") {
        bool entered = false, done = false;
        esp_err_t txResult = ESP_OK;
        hw.submitHook = [&] {
          std::unique_lock<std::mutex> lock(hw.mux);
          entered = true;
          hw.cv.notify_all();
          hw.cv.wait(lock, [] { return restartRequested() || hw.endTasks; });
          // The accepted frame completes while shutdown waits for its lease.
          hw.txPending = false;
        };
        hw.delayHook = [&] {
          hw.cv.notify_all();
          std::unique_lock<std::mutex> lock(hw.mux);
          CHECK(hw.cv.wait_for(lock, std::chrono::seconds(2), [&] { return done; }));
        };
        std::thread tx([&] {
          const auto rc = canBusTransmit(twai_message_t{});
          std::lock_guard<std::mutex> lock(hw.mux);
          txResult = rc;
          done = true;
          hw.cv.notify_all();
        });
        try {
          {
            std::unique_lock<std::mutex> lock(hw.mux);
            CHECK(hw.cv.wait_for(lock, std::chrono::seconds(2), [&] { return entered; }));
          }
          const auto started = millis();
          shutdownByRestart();
          CHECK(millis() - started < CAN_RESTART_DRAIN_TIMEOUT_MS);
          assertProtected();
        } catch (...) {
          {
            std::lock_guard<std::mutex> lock(hw.mux);
            hw.endTasks = true;
          }
          hw.cv.notify_all();
          tx.join();
          throw;
        }
        tx.join();
        CHECK(txResult == ESP_OK && g_activeCanOperations == 0);
        CHECK(hw.uninstalls == 0 && hw.deletes == 0);
      } else if (name == "shutdown_hold_failure") {
        hw.holdError = ESP_FAIL;
        shutdownByRestart();
        CHECK(restartRequested() && hw.padHigh && !hw.twaiSource);
        CHECK(hw.state == TWAI_STATE_STOPPED && hw.uninstalls == 0 && hw.deletes == 0);
      } else if (name == "warm_boot") {
        shutdownByRestart();
        assertProtected();
        // CPU/software state resets, but pad HOLD remains HIGH.
        g_restartRequested = g_txProtectionReady = g_driverInstalled = g_canReady = false;
        g_activeCanOperations = 0;
        g_canRxTaskHandle = g_canAlertTaskHandle = nullptr;
        hw.tasks.clear();
        hw.installed = hw.resourcesAlive = hw.ready = false;
        hw.latchHigh = hw.output = hw.twaiSource = hw.twaiHigh = false;
        hw.shutdown = nullptr;
        hw.registrations = hw.installs = hw.taskAttempts = 0;
        updatePad();
        CHECK(hw.padHigh && hw.held);
        boot();
        CHECK(canBusTransmit(twai_message_t{}) == ESP_OK && !hw.held);
      } else {
        CHECK(name == "running" || name == "bus_off" || name == "recovering" || name == "stopped");
        if (name == "bus_off") hw.state = TWAI_STATE_BUS_OFF;
        if (name == "recovering") hw.state = TWAI_STATE_RECOVERING;
        if (name == "stopped") hw.state = TWAI_STATE_STOPPED;
        shutdownByRestart();
        assertProtected();
        const auto stops = hw.stops, holds = hw.holdEnables;
        hw.shutdown();
        CHECK(hw.stops == stops && hw.holdEnables == holds);
        CHECK(hw.uninstalls == 0 && hw.deletes == 0 && hw.resourcesAlive);
      }
    }
    std::cout << "PASS restart guard " << name << '\n';
    return 0;
  } catch (const std::exception &e) {
    std::cerr << "FAIL: " << e.what() << '\n';
    return 1;
  }
}
