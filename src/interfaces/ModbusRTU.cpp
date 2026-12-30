/* @file ModbusRTU.cpp
 * @brief Implementation of the ModbusRTU class
 */

#include "ModbusRTU.h"
#include "drivers/ModbusUARTTiming.hpp"

namespace ModbusInterface {

// ===================================================================================
// PUBLIC METHODS
// ===================================================================================

RTU::RTU(ModbusHAL::UART& uart, Modbus::Role role, uint32_t responseMs)
    : IInterface(responseMs),
      _uartHAL(uart),
      _rxBuffer(_rxBuf.data(), _rxBuf.size()),
      _txBuffer(_txBuf.data(), _txBuf.size()),
      _txMutex(),
      _rxEventQueue(nullptr),
      _rxTxTaskHandle(nullptr)
{
    this->_role = role; 
}

RTU::~RTU() {
    if (_isInitialized) {
        _isInitialized = false; 
        killRxTxTask();
    }

    // Wait for an in-flight sendFrame() (the next ones see !_isInitialized)
    { Lock guard(_txMutex); }

    // Delete the FreeRTOS objects created in begin()
    beginCleanup();
}

/* @brief Initialize the RTU interface
 * @return SUCCESS if the interface has been initialized
 * @note Launches the rxTxTask in a dedicated thread
 */
RTU::Result RTU::begin() {
    if (_isInitialized) return Success();
    // FreeRTOS asserts on unsupported memory (e.g. a TCB in PSRAM).
    if (!portVALID_TCB_MEM(&_rxTxTaskBuffer) || !portVALID_STACK_MEM(_rxTxTaskStack))
        return Error(ERR_INIT_FAILED, "invalid static task memory");

    // Get UART event queue from HAL
    _rxEventQueue = _uartHAL.attachRTU();
    if (!_rxEventQueue) {
        return Error(ERR_INIT_FAILED, "UART HAL not ready or already attached");
    }

    // Flush parasitic UART events that occurred before RTU initialization
    uart_event_t dump;
    while (xQueueReceive(_rxEventQueue, &dump, 0) == pdTRUE) { }

    // Flush the buffers prior to starting the task
    _rxBuffer.clear();
    if (_uartHAL.flush_input() != ESP_OK) {
        beginCleanup();
        return Error(ERR_INIT_FAILED, "failed to flush UART input");
    }

    // Configure the first RX frame before the task can start processing traffic.
    if (_uartHAL.setTimeoutMicroseconds(_silenceOverrideUs.load()) != ESP_OK) {
        beginCleanup();
        return Error(ERR_CONFIG_FAILED, "failed to configure UART idle detection");
    }

    _isInitialized = true; // Needed for the task not to terminate prematurely

    // Create the RX/TX task
    _rxTxTaskParked = 0;
    _rxTxTaskHandle = xTaskCreateStatic(
        /*pxTaskCode*/      rxTxTask,
        /*pcName*/          "ModbusRTU_RxTxTask", 
        /*usStackDepth*/    RXTX_TASK_STACK_SIZE,
        /*pvParameters*/    this,
        /*uxPriority*/      tskIDLE_PRIORITY + 1,
        /*puxStackBuffer*/  _rxTxTaskStack,
        /*xTaskBuffer*/     &_rxTxTaskBuffer
    );

    // Cleanup resources if task creation failed
    if (!_rxTxTaskHandle) {
        _isInitialized = false;
        beginCleanup();
        return Error(ERR_INIT_FAILED, "failed to create rxTxTask");
    }
    
    return Success();
}

RTU::Result RTU::setSilenceTimeMs(uint32_t ms) {
    return setSilenceOverride(std::clamp<uint32_t>(ms, 1, UINT32_MAX / 1000) * 1000);
}

RTU::Result RTU::setSilenceTimeBaud() {
    return setSilenceOverride(0);
}

RTU::Result RTU::setSilenceOverride(uint32_t us) {
    Lock guard(_txMutex);
    if (_isInitialized && _uartHAL.setTimeoutMicroseconds(us) != ESP_OK)
        return Error(ERR_CONFIG_FAILED, "failed to update UART idle detection");
    _silenceOverrideUs = us;
    return Success();
}

RTU::Result RTU::sendFrame(const Modbus::Frame& frame, uint32_t /*exchangeId*/) {
    if (!_isInitialized) return Error(ERR_NOT_INITIALIZED);
    if (_role != Modbus::SERVER || frame.type != Modbus::RESPONSE)
        return Error(ERR_INVALID_MSG_TYPE, "sendFrame is for server responses");

    Lock guard(_txMutex);
    if (!_isInitialized) return Error(ERR_NOT_INITIALIZED);
    if (!_txBuffer.empty()) return Error(ERR_BUSY, "TX already in progress");

    if (ModbusCodec::RTU::encode(frame, _txBuffer) != ModbusCodec::SUCCESS) {
        _txBuffer.clear();
        return Error(ERR_INVALID_FRAME, "encoding failed");
    }

    if (!postTaskEvent(TASK_TX_REQUEST)) {
        _txBuffer.clear();
        return Error(ERR_BUSY, "UART event queue full");
    }
    return Success();
}

/* @brief Get the handle of the RX/TX task
 * @return The handle of the RX/TX task
 */
TaskHandle_t RTU::getRxTxTaskHandle() {
    return _rxTxTaskHandle;
}

// ===================================================================================
// PRIVATE METHODS
// ===================================================================================

/* @brief Clean up resources initialized in begin()
 * @note Called when the interface is destroyed
 */
void RTU::beginCleanup() {
    if (_rxEventQueue) _uartHAL.detachRTU();
    _rxEventQueue = nullptr;
}

/* @brief Kill the RX/TX task
 * @note Called when the interface is destroyed
 * @note Waits for the task to finish its current work (e.g. a transmission), then deletes
 *       it. A static task must not self-delete: its TCB & stack (members of this object)
 *       stay referenced until the idle task cleans it up.
 */
void RTU::killRxTxTask() {
    if (!_rxTxTaskHandle) return;
    if (_rxEventQueue) postTaskEvent(TASK_WAKE_UP);
    while (!_rxTxTaskParked || eTaskGetState(_rxTxTaskHandle) != eSuspended) {
        vTaskDelay(1);
    }
    vTaskDelete(_rxTxTaskHandle);
    _rxTxTaskHandle = nullptr;
}

/* @brief Post one of the rxTxTask's own events into the UART event queue
 * @return True if the event was queued (false if the queue is full)
 * @note Posted behind the pending UART events, which keeps their processing order
 */
bool RTU::postTaskEvent(TaskEvent taskEvent) {
    // Our events start at UART_EVENT_MAX (the driver's last enumerator): they can't collide with
    // the driver's types. They must also fit in the value range of uart_event_type_t (an enum
    // without fixed underlying type: the smallest bit-field holding its enumerators), as casting
    // an out-of-range value to it is undefined. Fails to compile if an SDK update breaks this.
    constexpr auto enumValueRangeMax = [](unsigned v) { unsigned m = 1; while (m <= v) m <<= 1; return m - 1; };
    static_assert(static_cast<unsigned>(TASK_TX_REQUEST) <= enumValueRangeMax(UART_EVENT_MAX),
                  "RTU task events don't fit in uart_event_type_t");

    uart_event_t event = {};
    event.type = static_cast<uart_event_type_t>(taskEvent);
    return xQueueSend(_rxEventQueue, &event, 0) == pdTRUE;
}

/* @brief Process a received Modbus frame
 * @param frameBytes: The frame to process
 * @return SUCCESS if the frame has been processed
 * @note This method is called by the rxTxTask exclusively
 */
RTU::Result RTU::processReceivedFrame(const ByteBuffer& frameBytes) {
    if (frameBytes.empty()) {
        return Error(ERR_INVALID_FRAME, "called with empty buffer, no frame to process");
    }

    Modbus::Debug::LOG_MSGF("Received raw data (%u bytes) from port %d", (uint32_t)frameBytes.size(), (int)_uartHAL.getPort());
    Modbus::Debug::LOG_HEXDUMP(frameBytes);

    Modbus::Frame receivedFrame;
    Modbus::MsgType msgType;

    switch (_role) {
        case Modbus::MASTER:
            msgType = Modbus::RESPONSE;
            break;
        case Modbus::SLAVE: {
            msgType = Modbus::REQUEST;
            _rtt.start(); // Start RTT for received slave request
            break;
        }
        default: 
            return Error(ERR_INVALID_ROLE, "invalid role set, cannot process incoming data");
    }

    auto decodeResult = ModbusCodec::RTU::decode(frameBytes, receivedFrame, msgType);
    // Let the exchange match this reply and report ERR_INVALID_RESPONSE instead of timing out.
    if (decodeResult != ModbusCodec::SUCCESS &&
        !(msgType == Modbus::RESPONSE && decodeResult == ModbusCodec::ERR_INVALID_REG_COUNT)) {
        // Slave: a request we can't decode (valid CRC) may still call for an exception (e.g.
        // unsupported function code): hand it to the application, which checks the slave ID
        // & answers it. Smallest frame with a CRC: slave ID + FC + CRC (4 bytes)
        if (_role != Modbus::SLAVE || frameBytes.size() < 4 ||
            !ModbusCodec::makeRejectedRequest(decodeResult, frameBytes[0], frameBytes[1], receivedFrame)) {
            return Error(ERR_INVALID_FRAME, "cannot decode received frame");
        }
        Modbus::Debug::LOG_MSG("Malformed request, handing it to the application to answer an exception");
    }

    Modbus::Debug::LOG_FRAME(receivedFrame, "Received frame successfully decoded");

    if (_role == Modbus::MASTER && receivedFrame.type == Modbus::RESPONSE) {
        _rtt.end(); // Terminate RTT for received master response
    }

    if (_role == Modbus::MASTER) _exchanges.receive(receivedFrame, xTaskGetTickCount());
    else notifyCallbacks(receivedFrame, 0);
    return Success();
}

/* @brief Handle an UART event
 * @param event: The UART event to handle
 * @return SUCCESS if no critical error occured (buffer filled or event skipped)
 * @note This method is called by the rxTxTask exclusively
 */
RTU::Result RTU::handleUartEvent(const uart_event_t& event) {
    switch (event.type) {
        case UART_DATA: {
            // Read data from UART driver if event.size > 0
            if (event.size > 0) {
                // Frame longer than a Modbus frame: drop it whole, including the bytes
                // still in the UART driver (they'd be read as the start of the next frame)
                if (event.size > _rxBuffer.free_space()) {
                    _rxBuffer.clear();
                    if (_uartHAL.flush_input() != ESP_OK) return Error(ERR_RX_FAILED, "UART flush failed");
                    return Error(ERR_RX_FAILED, "RX frame too long, flushing RX & UART buffers");
                }

                // Read the event's data from the UART driver
                size_t toReadFromEvent = event.size;
                uint8_t* writePtr = _rxBuffer.end();
                size_t currentSize = _rxBuffer.size();
                _rxBuffer.resize(currentSize + toReadFromEvent);
                int bytesActuallyRead = _uartHAL.read(writePtr, toReadFromEvent, 0); // 0 ticks_to_wait as data is already in driver queue
                
                // If we read some bytes, adjust buffer size & print received data size
                // Normally, bytesActuallyRead equals toReadFromEvent (the event's bytes are
                // already in the driver buffer)
                if (bytesActuallyRead > 0) {
                    _rxBuffer.trim(currentSize + bytesActuallyRead);
                    // A saturated hardware timeout can be shorter than the requested gap.
                    // Credit only the silence the UART has already measured.
                    const auto now = TIME_US();
                    const auto idle = event.timeout_flag ? _uartHAL.rxIdleUs() : 0;
                    _lastRxByteTimeUs = now - std::min(now, idle);
                    Modbus::Debug::LOG_MSGF("Pulled %d bytes from UART into RX buffer, total %u", bytesActuallyRead, (uint32_t)_rxBuffer.size());
                }

                // If read returned <0, it indicates an UART error, we flush everything
                if (bytesActuallyRead < 0) {
                    _rxBuffer.clear();
                    if (_uartHAL.flush_input() != ESP_OK) return Error(ERR_RX_FAILED, "UART flush failed");
                    return Error(ERR_RX_FAILED, "UART RX error from HAL, flushing RX & UART buffers");
                }

                if (bytesActuallyRead == 0) {
                    // This case (expected data but read 0 bytes without error) should be rare with
                    // event-driven reads (e.g. driver buffer flushed meanwhile). Drop the space
                    // reserved for the event, print a log and skip the event.
                    _rxBuffer.trim(currentSize);
                    Modbus::Debug::LOG_MSGF("Warning: read no bytes from UART, expected %d", toReadFromEvent);
                }
            }

            // If RX timeout occurred (event.timeout_flag is true), process the accumulated data as a frame
            if (event.timeout_flag) {
                Modbus::Debug::LOG_MSGF("Silence time detected by UART driver, processing RX buffer (%u bytes)", (uint32_t)_rxBuffer.size());
                flushRxFrame();
            }
            break;
        }
        case UART_FIFO_OVF:
        case UART_BUFFER_FULL: 
            // HW buffer full (Modbus peer is probably flooding us), we flush everything
            _rxBuffer.clear();
            if (_uartHAL.flush_input() != ESP_OK) return Error(ERR_RX_FAILED, "UART flush failed");
            return Error(ERR_RX_FAILED, "UART overflow/full, flushing RX & UART buffers");
        case UART_FRAME_ERR:
        case UART_PARITY_ERR:
            // HW error, we skip the event
            return Error(ERR_RX_FAILED, "UART frame or parity error");
        default:
            // This case should never happen, we just print a log and skip the event
            Modbus::Debug::LOG_MSGF("Unhandled UART event detected (type %d, size %d)", event.type, event.size);
            return Error(ERR_RX_FAILED, "unhandled UART event");
    }
    return Success();
}

/* @brief Decode the accumulated RX buffer as one complete frame, then clear it
 * @note Called by the rxTxTask exclusively, from either the hardware idle-timeout event or the
 *       software silence fallback. Safe to call with an empty buffer (no-op).
 */
void RTU::flushRxFrame() {
    if (_rxBuffer.size() > 0) {
        processReceivedFrame(_rxBuffer);
    }
    _rxBuffer.clear();
}

/* @brief Handle a TX request
 * @return SUCCESS if the TX request has been handled
 * @note This method is called by the rxTxTask exclusively
 */
RTU::Result RTU::handleTxRequest() {
    Result send_res;

    if (_txBuffer.size() > 0) { 
        Modbus::Debug::LOG_MSGF("rxTxTask sending raw frame (%u bytes) from port %d", (uint32_t)_txBuffer.size(), (int)_uartHAL.getPort());
        Modbus::Debug::LOG_HEXDUMP(_txBuffer);

        // Wait for the silence time to pass if needed.
        // The silence is a minimum gap, so over-waiting is harmless. Yield the millisecond-scale
        // portion to the scheduler (vTaskDelay) instead of busy-waiting it, then re-measure and
        // busy-wait only the sub-millisecond remainder for precision. Re-measuring guarantees the
        // minimum silence regardless of tick granularity / vTaskDelay alignment.
        // Read once: a setter may change it meanwhile (the subtraction would wrap)
        const auto manual = _silenceOverrideUs.load();
        const uint64_t silenceUs = manual ? manual : ModbusHAL::timing::silenceUs(_uartHAL.getBaudrate());
        const auto lastActivity = std::max(_lastTxTimeUs, _lastRxByteTimeUs);
        uint64_t elapsedUs = TIME_US() - lastActivity;
        if (elapsedUs < silenceUs) {
            uint64_t remainingUs = silenceUs - elapsedUs;
            if (remainingUs >= 1000) {
                WAIT_MS(static_cast<uint32_t>(remainingUs / 1000));
            }
            elapsedUs = TIME_US() - lastActivity;
            if (elapsedUs < silenceUs) {
                WAIT_US(static_cast<uint32_t>(silenceUs - elapsedUs));
            }
        }

        // Send the frame & update the last TX time
        size_t sent_len = _uartHAL.write(_txBuffer.data(), _txBuffer.size());
        _lastTxTimeUs = TIME_US(); // Update the last TX time

        // Check if the frame was sent successfully
        if (sent_len < _txBuffer.size()) {
            send_res = Error(ERR_SEND_FAILED, "UART HAL write error or partial send");
        } else {
            send_res = Success();
            if (_role == Modbus::SLAVE) _rtt.end(); // End RTT for sent slave response
            Modbus::Debug::LOG_MSG("Frame sent successfully");
        }
    } else { 
        send_res = Error(ERR_SEND_FAILED, "TX request processed but TX buffer was empty");
    }

    if (_role == Modbus::MASTER) {
        _txBuffer.clear();
        return send_res;
    }

    Lock guard(_txMutex);
    _txBuffer.clear();
    return send_res;
}

void RTU::processNextEvent() {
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

/* @brief Main task for the RX/TX operations
 * @brief - Waits for the next event in the queues (UART event or TX request)
 * @brief - Calls handleUartEvent() or handleTxRequest() accordingly
 * @brief - Suspends on shutdown for deletion by killRxTxTask()
 * @param rtu: The pointer to the RTU interface
 * @note This task is started in begin()
 */
void RTU::rxTxTask(void* rtu) { 
    RTU* self = static_cast<RTU*>(rtu);

    while (self->_isInitialized) self->processNextEvent();

    Modbus::Debug::LOG_MSGF("Modbus RxTx Task stopping for UART port %d", self->_uartHAL.getPort());
    self->_rxTxTaskParked = 1; // Last access to the object
    vTaskSuspend(nullptr);     // Deleted by killRxTxTask()
}

} // namespace ModbusInterface