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
using Mutex = std::timed_mutex;
struct Lock {
    std::unique_lock<Mutex> guard;
    explicit Lock(Mutex& m, TickType_t ticks = UINT32_MAX) : guard(m, std::defer_lock) {
        if (ticks == UINT32_MAX) guard.lock();
        // isLocked() reads the outcome from the guard, as on FreeRTOS.
        else if (!ticks) (void)guard.try_lock();
        else (void)guard.try_lock_for(std::chrono::milliseconds(ticks));
    }
    bool isLocked() const { return guard.owns_lock(); }
};
class BinarySemaphore {
    Mutex mutex;
    std::condition_variable_any cv;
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
using Modbus::Lock;
}
