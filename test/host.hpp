#pragma once

#include <cassert>
#include <cstdint>
#include <utility>

// Single-threaded tests advance ExchangeQueue explicitly. A missing signal
// means the wait expired. Blocking and scheduling are tested on the boards.
using TickType_t = uint32_t;
constexpr TickType_t portTICK_PERIOD_MS = 1;
constexpr TickType_t portMAX_DELAY = UINT32_MAX;
#define configASSERT(c) assert(c)

using TaskHandle_t = const void*;
inline TaskHandle_t xTaskGetCurrentTaskHandle() {
    static int caller;
    return &caller;
}
inline TickType_t xTaskGetTickCount() { return 0; }
inline TickType_t delayedTicks = 0;
inline void vTaskDelay(TickType_t ticks) { delayedTicks += ticks; }

namespace Modbus {
struct Mutex { bool held = false; };

class Lock {
    Mutex& mutex;
    bool acquired;
public:
    explicit Lock(Mutex& m, TickType_t wait = portMAX_DELAY)
        : mutex(m), acquired(!std::exchange(m.held, true)) {
        assert(acquired || wait != portMAX_DELAY);
    }
    ~Lock() { if (acquired) mutex.held = false; }
    bool isLocked() const { return acquired; }
};

class BinarySemaphore {
    bool available = true;
public:
    bool take(TickType_t wait = portMAX_DELAY) {
        assert(available || wait != portMAX_DELAY);
        return std::exchange(available, false);
    }
    bool tryTake() { return take(0); }
    void give() { assert(!available); available = true; }
};
}

namespace ModbusInterface {
using Modbus::Mutex;
using Modbus::Lock;
}
