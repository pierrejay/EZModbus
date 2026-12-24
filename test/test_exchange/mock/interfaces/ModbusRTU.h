#pragma once

// Drive the production event loop one iteration at a time with a fake UART.
#include <cassert>
#include <deque>

namespace ModbusHAL {
struct UART {
    static constexpr size_t MAX_ACTIVE_EVENTS = 20;
    Modbus::ExchangeQueue* queue = nullptr;
    void (*step)(void*) = nullptr;
    void* task = nullptr;
    void run() {
        auto previous = currentTask;
        currentTask = task;
        step(task);
        currentTask = previous;
    }
    struct Event { int type; Modbus::Frame reply; };
    std::deque<Event> events;
    std::vector<uint16_t> sent;
    bool failTx = false;
    unsigned getRxFrameGapTimeoutUs() { return 1750; }
};
}

namespace ModbusInterface {
using uart_event_t = ModbusHAL::UART::Event;
constexpr bool pdTRUE = true;
inline bool xQueueReceive(std::deque<uart_event_t>& events, uart_event_t* out, TickType_t) {
    if (events.empty()) return false;
    *out = events.front();
    events.pop_front();
    return true;
}
struct RTU : IInterface {
    explicit RTU(ModbusHAL::UART& uart, Modbus::Role role, uint32_t ms = EZMODBUS_RESPONSE_TIMEOUT_MS)
        : IInterface(ms), _uartHAL(uart), _rxEventQueue(uart.events) { _role = role; }
    unsigned replyAttempts = 0;
    Result sendFrame(const Modbus::Frame&, uint32_t) override {
        ++replyAttempts;
        return _role == Modbus::SERVER ? SUCCESS : ERR_INVALID_ROLE;
    }
    void wakeExchange() override { _exchanges.wake([this] { return postTaskEvent(TASK_WAKE_UP); }); }
    ModbusHAL::UART& _uartHAL;
    std::deque<uart_event_t>& _rxEventQueue;
    bool _isInitialized = false;
    TaskHandle_t getRxTxTaskHandle() override { return this; }
    Result begin() override {
        _isInitialized = true;
        _uartHAL.queue = &_exchanges;
        _uartHAL.step = [](void* self) { static_cast<RTU*>(self)->processNextEvent(); };
        _uartHAL.task = this;
        return SUCCESS;
    }
    static constexpr unsigned RXTX_QUEUE_CHECK_TIMEOUT_MS = 100;
    enum { TASK_WAKE_UP, TASK_TX_REQUEST, UART_DATA };
    bool postTaskEvent(int type) {
        if (_rxEventQueue.size() == _uartHAL.MAX_ACTIVE_EVENTS) return false;
        _rxEventQueue.push_back({type, {}});
        return true;
    }
    struct { void start() {} } _rtt;
    uint8_t bytes[ModbusCodec::RTU::MAX_FRAME_SIZE];
    ByteBuffer _txBuffer{bytes, sizeof(bytes)};
    std::vector<uint8_t> _rxBuffer;
    uint64_t _lastRxByteTimeUs = 0;
    void flushRxFrame() { _rxBuffer.clear(); }
    Result handleTxRequest() {
        Modbus::Frame request;
        if (ModbusCodec::RTU::decode(_txBuffer, request, Modbus::REQUEST) != ModbusCodec::SUCCESS) std::abort();
        _uartHAL.sent.push_back(request.regAddress);
        _txBuffer.clear();
        return _uartHAL.failTx ? ERR_SEND_FAILED : SUCCESS;
    }
    void handleUartEvent(uart_event_t& event) { _exchanges.receive(event.reply, testTicks); }
    void processNextEvent();
};
}
#include "interfaces/ModbusRTUTask.hpp"
