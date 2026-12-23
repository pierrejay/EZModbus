#pragma once

#include <atomic>
#include <chrono>
#include <cstdlib>
#include <condition_variable>
#include <cstdint>
#include <mutex>

// Model the existing FreeRTOS wrappers, including the initially available token.
// One host tick is one millisecond. Transport time is injected separately.
using TickType_t = uint32_t;
namespace Modbus {
using Mutex = std::mutex;
using Lock = std::lock_guard<Mutex>;
class BinarySemaphore {
    Mutex mutex;
    std::condition_variable cv;
    bool available = true;
public:
    bool take(TickType_t ticks = UINT32_MAX) {
        std::unique_lock<Mutex> guard(mutex);
        if (!cv.wait_for(guard, std::chrono::milliseconds(ticks), [&] { return available; })) return false;
        available = false;
        return true;
    }
    bool tryTake() { return take(0); }
    void give() {
        Lock guard(mutex);
        if (available) std::abort();
        available = true;
        cv.notify_one();
    }
};
}

#include <cassert>
#define configASSERT(c) assert(c)
constexpr unsigned portTICK_PERIOD_MS = 1;
constexpr unsigned portMAX_DELAY = UINT32_MAX;
using TaskHandle_t = const void*;
inline int applicationTask;
inline thread_local TaskHandle_t currentTask = &applicationTask;
inline TaskHandle_t xTaskGetCurrentTaskHandle() { return currentTask; }
inline std::atomic<TickType_t> testTicks{0};
inline thread_local TickType_t delayedTicks = 0;
inline void vTaskDelay(TickType_t ticks) { delayedTicks += ticks; }
inline TickType_t xTaskGetTickCount() { return testTicks; }
inline TickType_t pdMS_TO_TICKS(unsigned ms) { return ms; }
inline uint64_t TIME_US() { return testTicks * 1000ULL; }

namespace ModbusInterface {
using Modbus::Mutex;
struct Lock {
    std::unique_lock<Mutex> guard;
    explicit Lock(Mutex& m) : guard(m) {}
    Lock(Mutex& m, int) : guard(m, std::try_to_lock) {}
    bool isLocked() const { return guard.owns_lock(); }
};
}
