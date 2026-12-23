/* @file ModbusRTU.h
 * @brief ModbusRTU class header
 */

#pragma once

#include "core/ModbusCore.h"
#include "core/ModbusCodec.hpp"
#include "interfaces/ModbusInterface.hpp"
#include "utils/ModbusDebug.hpp"
#include "drivers/ModbusHAL_UART.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"

#ifndef EZMODBUS_RTU_TASK_STACK_SIZE // RTU RX/TX task stack size (bytes)
    #ifdef EZMODBUS_DEBUG
        #define EZMODBUS_RTU_TASK_STACK_SIZE 6144
    #else
        #define EZMODBUS_RTU_TASK_STACK_SIZE 4096
    #endif
#endif


namespace ModbusInterface {

class RTU : public IInterface {
public:
    // ===================================================================================
    // CONSTANTS
    // ===================================================================================

    static constexpr uint32_t RXTX_QUEUE_CHECK_TIMEOUT_MS = 100;

    // Tasks stack sizes
    static constexpr uint32_t RXTX_TASK_STACK_SIZE = (uint32_t)EZMODBUS_RTU_TASK_STACK_SIZE;

    // ===================================================================================
    // DATA STRUCTURES
    // ===================================================================================

    /* @brief Dedicated struct to measure the round trip time of a transaction (inbound or outbound) */
    struct RoundTripTimer {
        uint64_t startUs = 0;
        uint64_t storeUs = 0;

    #ifdef EZMODBUS_DEBUG
        inline void store() {
            storeUs = TIME_US();
        }

        inline void start(uint64_t* storeUs = nullptr) {
            if (storeUs) {
                startUs = *storeUs;
            } else {
                startUs = TIME_US();
            }
        }

        inline void end(uint64_t* storeUs = nullptr) const {
            uint64_t endUs;
            if (storeUs) {
                endUs = *storeUs;
            } else {
                endUs = TIME_US();
            }
            uint64_t deltaUs = (endUs - startUs);
            Modbus::Debug::LOG_MSGF("RTT: %d us", (uint32_t)deltaUs);
        }
    #else // Do not use the RTT if debug is disabled
        void start(uint64_t* storeUs = nullptr) {}
        void end(uint64_t* storeUs = nullptr) const {}
        void store() {}
    #endif
    };

    // ===================================================================================
    // CONSTRUCTOR & PUBLIC METHODS
    // ===================================================================================

    explicit RTU(ModbusHAL::UART& uart, Modbus::Role role = Modbus::MASTER,
                 uint32_t responseMs = EZMODBUS_RESPONSE_TIMEOUT_MS);
    virtual ~RTU();

    Result begin() override;
    Result setSilenceTimeMs(uint32_t silenceTimeMs);
    Result setSilenceTimeBaud(); 
    Result sendFrame(const Modbus::Frame& frame, uint32_t exchangeId, TxResultCallback txCallback, void* ctx) override;
    bool isReady() override;
    void waitTxCallbackDone(void* ctx) override;
    TaskHandle_t getRxTxTaskHandle() override;

private:
    // ===================================================================================
    // PRIVATE MEMBERS
    // ===================================================================================

    void wakeExchange() override {
        _exchanges.wake([this] { return postTaskEvent(TASK_WAKE_UP); });
    }

    // Serial communication
    ModbusHAL::UART& _uartHAL;
    std::atomic<uint32_t> _silenceTimeUs{0}; // Silence to observe between frames (RX + TX). Set by the API callers, read by the rxTxTask
    uint64_t _lastTxTimeUs = 0; // Last time a frame was sent (used to enforce the silence time for TX)
    uint64_t _lastRxByteTimeUs = 0; // Last time bytes were pulled into _rxBuffer (frame-gap backstop, see rxTxTask)
    std::atomic<uint32_t> _isInitialized{0}; // Read by the rxTxTask & the API callers

    // Data buffers & protection
    std::array<uint8_t, ModbusCodec::RTU::MAX_FRAME_SIZE> _rxBuf;
    ByteBuffer _rxBuffer; // Linked to _rxBuf
    std::array<uint8_t, ModbusCodec::RTU::MAX_FRAME_SIZE> _txBuf;
    ByteBuffer _txBuffer; // Linked to _txBuf
    Mutex _txMutex; // Protects access to _txBuffer
    TxResultCallback _txResultCallback; // Stores callback to be called with TX result
    void* _txCallbackCtx; // Stores context for TX callback
    TxResultCallback _txCbFn = nullptr; // TX callback being called (slot already free) & its context,
    void* _txCbCtx = nullptr;           // under _txMutex
    
    // Data processing
    // _rxEventQueue: UART event queue (only the handle, belongs to HAL layer). The rxTxTask waits
    // on it alone: its own events (TaskEvent) are posted into it as UART event types beyond the
    // driver's range, so that no QueueSet is needed (a queue fed by the UART ISR can't be safely
    // added to / removed from a set)
    QueueHandle_t _rxEventQueue = nullptr;
    enum TaskEvent : int {
        TASK_WAKE_UP = UART_EVENT_MAX,  // Wake up the task so that it checks _isInitialized
        TASK_TX_REQUEST                 // A frame is ready in _txBuffer
    };
    bool postTaskEvent(TaskEvent taskEvent);

    // Miscellaneous
    RoundTripTimer _rtt{};

    // ===================================================================================
    // PRIVATE METHODS
    // ===================================================================================

    void beginCleanup();
    void killRxTxTask();
    Result processReceivedFrame(const ByteBuffer& frameBytes);
    Result updateUartIdleDetection();

    // Utility methods for rxTxTask
    Result handleUartEvent(const uart_event_t& event);
    void flushRxFrame(); // Decode & clear the accumulated RX buffer as one complete frame
    Result handleTxRequest();

    // ===================================================================================
    // TASKS
    // ===================================================================================

    void processNextEvent();
    static void rxTxTask(void* rtu);
    StaticTask_t _rxTxTaskBuffer;
    StackType_t _rxTxTaskStack[RXTX_TASK_STACK_SIZE];
    TaskHandle_t _rxTxTaskHandle = nullptr;
    std::atomic<uint32_t> _rxTxTaskParked{0}; // Set by the task once it no longer uses this object (see killRxTxTask())

    // ===================================================================================
    // HELPER METHODS
    // ===================================================================================

    // Conversion of UART event types to strings
    static constexpr const char* toString(uart_event_type_t event_type) {
        switch (event_type) {
            case UART_DATA: return "data received";
            case UART_BREAK: return "break detected";
            case UART_BUFFER_FULL: return "buffer full";
            case UART_FIFO_OVF: return "FIFO overflow";
            case UART_FRAME_ERR: return "frame error";
            case UART_PARITY_ERR: return "parity error";
            case UART_DATA_BREAK: return "data and break";
            case UART_PATTERN_DET: return "pattern detected";
            default: return "unknown event type";
        }
    }
};

} // namespace ModbusInterface