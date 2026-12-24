#pragma once

// Shared with the native UART simulation. Run one iteration of the RTU task.
namespace ModbusInterface {

inline void RTU::processNextEvent() {
    // Poll partial frames quickly for the software silence fallback.
    TickType_t wait = _rxBuffer.empty() ? pdMS_TO_TICKS(RXTX_QUEUE_CHECK_TIMEOUT_MS)
                                        : pdMS_TO_TICKS(1);
    if (!wait) wait = 1;
    if (_role == Modbus::MASTER) {
        const auto sleep = _exchanges.poll(xTaskGetTickCount(), wait);
        if (sleep || _rxBuffer.empty()) wait = sleep;
    }

    // Even when TX is due (wait == 0), consume preceding UART events first.
    // The local RX buffer may be empty while a complete reply is in the driver.
    uart_event_t event;
    if (xQueueReceive(_rxEventQueue, &event, wait) == pdTRUE) {
        switch (static_cast<int>(event.type)) {
            case TASK_TX_REQUEST:
                handleTxRequest();
                break;
            case TASK_WAKE_UP:
                if (_role == Modbus::MASTER) _exchanges.wakeConsumed();
                break;
            default:
                handleUartEvent(event);
        }
        return;
    }
    if (!_isInitialized) return;
    if (!_rxBuffer.empty()) {
        const uint64_t gap = _uartHAL.getRxFrameGapTimeoutUs();
        if (gap && TIME_US() - _lastRxByteTimeUs >= gap) flushRxFrame();
    } else if (!wait && _role == Modbus::MASTER && _exchanges.prepareTx(_txBuffer)) {
        _rtt.start();
        const auto result = handleTxRequest();
        _exchanges.transmitted(result == SUCCESS, xTaskGetTickCount(), _extendedSlaveIds);
    }
}

} // namespace ModbusInterface
