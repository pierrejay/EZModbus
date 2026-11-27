/**
 * @file ModbusBridge.hpp
 * @brief Modbus bridge implementation
 */

#pragma once

#include "core/ModbusCore.h"
#include "interfaces/ModbusInterface.hpp"
#include "interfaces/ModbusTCP.h" // TCP server transaction safety timeout
#include "utils/ModbusDebug.hpp"
#include "freertos/timers.h"

#ifndef EZMODBUS_BRIDGE_TIMEOUT_MS // Bridge response timeout (ms)
    #define EZMODBUS_BRIDGE_TIMEOUT_MS 1000
#endif
#ifndef EZMODBUS_BRIDGE_QUEUE_SIZE // Requests waiting for the device behind the bridge (#)
    #define EZMODBUS_BRIDGE_QUEUE_SIZE 4
#endif

namespace Modbus {

class Bridge {
public:
// ===================================================================================
// CONSTANTS
// ===================================================================================

    // Max time for the device behind the bridge to answer, before replying a
    // GATEWAY_TARGET_DEVICE_FAILED_TO_RESPOND exception to the requester
    static constexpr uint32_t DEFAULT_TIMEOUT_MS = (uint32_t)EZMODBUS_BRIDGE_TIMEOUT_MS;
    // Requests received while one is forwarded wait their turn; beyond, SLAVE_DEVICE_BUSY
    static constexpr size_t QUEUE_SIZE = (size_t)EZMODBUS_BRIDGE_QUEUE_SIZE;
    static_assert(QUEUE_SIZE > 0, "EZMODBUS_BRIDGE_QUEUE_SIZE must be at least 1");
    // A TCP server side closes a request's transaction after its safety timeout: the bridge must
    // answer before, or its late answer would go to the next request
    static constexpr uint32_t MAX_TIMEOUT_MS = ModbusInterface::TCP::TCP_TRANSACTION_SAFETY_TIMEOUT_MS - 1;
    static constexpr TickType_t TIMER_CMD_TOUT_TICKS = pdMS_TO_TICKS(5) > 0 ? pdMS_TO_TICKS(5) : 1; // Bounded wait for FreeRTOS timer commands

// ===================================================================================
// RESULT TYPES
// ===================================================================================
   
    enum Result {
        SUCCESS,
        ERR_INIT_FAILED
    };
    static constexpr const char* toString(Result result) {
        switch (result) {
            case SUCCESS: return "success";
            case ERR_INIT_FAILED: return "init failed";
            default: return "unknown";
        }
    }

    // Helper to cast an error
    // - Returns a Result
    // - Captures point of call context & prints a log message when debug 
    // is enabled. No overhead when debug is disabled (except for
    // the desc string, if any)
    static inline Result Error(Result res, const char* desc = nullptr
                        #ifdef EZMODBUS_DEBUG
                        , Modbus::Debug::CallCtx ctx = Modbus::Debug::CallCtx()
                        #endif
                        ) {
        #ifdef EZMODBUS_DEBUG
            if (desc && *desc != '\0') {
                Modbus::Debug::LOG_MSGF_CTX(ctx, "Error: %s (%s)", toString(res), desc);
            } else {
                Modbus::Debug::LOG_MSGF_CTX(ctx, "Error: %s", toString(res));
            }
        #endif
        return res;
    }

    // Helper to cast a success
    // - Returns Result::SUCCESS
    // - Captures point of call context & prints a log message when debug 
    // is enabled. No overhead when debug is disabled (except for
    // the desc string, if any)
    static inline Result Success(const char* desc = nullptr
                          #ifdef EZMODBUS_DEBUG
                          , Modbus::Debug::CallCtx ctx = Modbus::Debug::CallCtx()
                          #endif
                          ) {
        #ifdef EZMODBUS_DEBUG
            if (desc && *desc != '\0') {
                Modbus::Debug::LOG_MSGF_CTX(ctx, "Success: %s", desc);
            }
        #endif
        return SUCCESS;
    }

// ===================================================================================
// CONSTRUCTOR & PUBLIC METHODS
// ===================================================================================
    
    /* @brief Constructor taking the two interfaces to link
     * @note The bridge recognizes the role of each interface
     *       (they must be different otherwise init will fail)
     * @param Interface1 The first interface
     * @param Interface2 The second interface
     * @param timeoutMs Max time for the device behind the bridge to answer a request
     */
    Bridge(ModbusInterface::IInterface& Interface1, 
           ModbusInterface::IInterface& Interface2,
           uint32_t timeoutMs = DEFAULT_TIMEOUT_MS)
        : interface1(Interface1)
        , interface2(Interface2)
        , _timeoutMs(timeoutMs) {}

    /* @brief Destructor
     * @note Waits until the timeout timer is deleted and its callback can't run anymore
     * @note Detaches from the interfaces, which must outlive the bridge
     */
    ~Bridge() {
        // No request forwarded anymore: the queue is dropped, and a pump running elsewhere stops
        {
            Lock guard(_pendingMutex);
            _stopping = true;
            _queueCount = 0;
        }
        while (true) {
            {
                Lock guard(_pendingMutex);
                if (!_pumping) break;
            }
            vTaskDelay(1);
        }
        // The interfaces & the timer must not call this object anymore: a request still held by
        // the master interface is aborted (best effort), and its TX result waited for
        interface1.removeRcvCallbacks(this);
        interface2.removeRcvCallbacks(this);
        if (_timer) {
            xTimerDelete(_timer, portMAX_DELAY);
            // Fence: runs in the timer daemon after the delete command, once no callback can run
            if (xTaskGetCurrentTaskHandle() != xTimerGetTimerDaemonTaskHandle()) {
                while (_timerFence.tryTake()) {} // Purge the semaphore
                xTimerPendFunctionCall([](void* ctx, uint32_t) {
                    static_cast<Bridge*>(ctx)->_timerFence.giveForce();
                }, this, 0, portMAX_DELAY);
                _timerFence.take();
            }
            _timer = nullptr;
        }
        if (masterInterface) {
            // Under the mutex: a late TX result finds the request closed
            Lock guard(_pendingMutex);
            if (_pendingActive) masterInterface->release(_pendingDownstreamId, true);
            _pendingActive = false;
        }
        interface1.waitTxCallbackDone(this);
        interface2.waitTxCallbackDone(this);
    }

    Bridge(const Bridge&) = delete;
    Bridge& operator=(const Bridge&) = delete;

    /* @brief Initialize the bridge
     * @return The result of the initialization
     */
    Result begin() {
        if (_timeoutMs > MAX_TIMEOUT_MS) {
            return Error(ERR_INIT_FAILED, "timeout must be below EZMODBUS_TCP_TXN_SAFETY_TIMEOUT");
        }

        // Both interfaces must have a different role
        if (interface1.getRole() == interface2.getRole()) {
            return Error(ERR_INIT_FAILED, "both interfaces must not have the same role");
        }

        // Determine which interface is the master and which is the slave
        if (interface1.getRole() == Modbus::MASTER) {
            masterInterface = &interface1;
            slaveInterface = &interface2;
        } else {
            masterInterface = &interface2;
            slaveInterface = &interface1;
        }

        // Response timeout timer (period rounded up: it must not fire before the timeout)
        if (!_timer) {
            TickType_t periodTicks = (_timeoutMs + portTICK_PERIOD_MS - 1) / portTICK_PERIOD_MS;
            if (periodTicks == 0) periodTicks = 1;
            _timer = xTimerCreateStatic("ModbusBridge", periodTicks, pdFALSE, this, timeoutCallback, &_timerBuf);
            if (!_timer) {
                return Error(ERR_INIT_FAILED, "failed to create timeout timer");
            }
        }

        // Both interfaces must be initialized
        auto resInitMaster = masterInterface->begin();
        if (resInitMaster != ModbusInterface::IInterface::SUCCESS) {
            return Error(ERR_INIT_FAILED, "failed to initialize master interface");
        }   
        auto resInitSlave = slaveInterface->begin();
        if (resInitSlave != ModbusInterface::IInterface::SUCCESS) {
            return Error(ERR_INIT_FAILED, "failed to initialize slave interface");
        }
        
        // Registered once whatever the number of calls, and none left if begin() fails
        interface1.removeRcvCallbacks(this);
        interface2.removeRcvCallbacks(this);

        // Configure the master interface callback to redirect to the slave
        auto resSetCbMaster = masterInterface->setRcvCallback([](const Modbus::Frame& frame, uint32_t exchangeId, void* ctx) {
            auto* self = static_cast<Bridge*>(ctx);
            if (frame.type == Modbus::RESPONSE) { // The master interface only sends responses back to the slave
                self->forwardResponse(frame, exchangeId);
            }
        }, this);
        if (resSetCbMaster != ModbusInterface::IInterface::SUCCESS) {
            return Error(ERR_INIT_FAILED, "failed to set master interface callback");
        }

        // Configure the slave interface callback to redirect to the master
        auto resSetCbSlave = slaveInterface->setRcvCallback([](const Modbus::Frame& frame, uint32_t exchangeId, void* ctx) {
            auto* self = static_cast<Bridge*>(ctx);
            if (frame.type == Modbus::REQUEST) { // The slave interface only forwards requests to the master
                self->forwardRequest(frame, exchangeId);
            }
        }, this);
        if (resSetCbSlave != ModbusInterface::IInterface::SUCCESS) {
            masterInterface->removeRcvCallbacks(this);
            return Error(ERR_INIT_FAILED, "failed to set slave interface callback");
        }

        return Success();
    }

private:
// ===================================================================================
// PRIVATE MEMBERS
// ===================================================================================
    
    // References to the two "real" interfaces
    ModbusInterface::IInterface& interface1;
    ModbusInterface::IInterface& interface2;
    // Aliases depending on their respective roles
    ModbusInterface::IInterface* masterInterface = nullptr;
    ModbusInterface::IInterface* slaveInterface = nullptr;

    // Request forwarded to the master side, waiting for its response
    uint32_t _timeoutMs;
    Mutex _pendingMutex;           // Protects the pending request (accessed by both interfaces' tasks & the timer)
    bool _pendingActive = false;
    bool _txPending = false;       // TX result of the last forwarded request not back yet
    Modbus::FrameMeta _pending;
    uint32_t _pendingUpstreamId = 0;   // Exchange the pending request was received with on the slave side
    uint32_t _pendingDownstreamId = 0; // Its exchange on the master side
    bool _pendingBroadcast = false;    // No response expected: ends with its TX result, no timeout
    uint32_t _pendingStartMs = 0;

    // Requests waiting their turn (FIFO). The oldest one stays in place while it's being sent
    struct QueuedRequest {
        Modbus::Frame frame;
        uint32_t upstreamId; // Exchange it was received with on the slave side
    };
    QueuedRequest _queue[QUEUE_SIZE];
    size_t _queueHead = 0;
    size_t _queueCount = 0;
    bool _pumping = false;   // A task is forwarding the queued requests (see pump())
    bool _stopping = false;  // Destruction: nothing forwarded anymore
    TimerHandle_t _timer = nullptr;
    StaticTimer_t _timerBuf;
    BinarySemaphore _timerFence;   // Signals that the timer daemon processed the timer deletion

// ===================================================================================
// PRIVATE METHODS
// ===================================================================================

    /* @brief Queue a request from the slave side, to be forwarded to the master side in turn
     * @param upstreamId The exchange the request was received with: its answer goes back with it
     * @note Queue full: SLAVE_DEVICE_BUSY (nothing for a broadcast)
     */
    void forwardRequest(const Modbus::Frame& request, uint32_t upstreamId) {
        // The slave interface couldn't decode the request: answer its exception directly
        if (request.exceptionCode != Modbus::NULL_EXCEPTION) {
            if (!Modbus::isBroadcastId(request.slaveId)) {
                Modbus::Frame exception;
                Modbus::makeException(request, exception, request.exceptionCode);
                slaveInterface->sendFrame(exception, upstreamId, nullptr, nullptr);
            }
            return;
        }

        bool queued = false;
        {
            Lock guard(_pendingMutex);
            if (_stopping) return;
            if (_queueCount < QUEUE_SIZE) {
                QueuedRequest& entry = _queue[(_queueHead + _queueCount) % QUEUE_SIZE];
                entry.frame = request;
                entry.upstreamId = upstreamId;
                _queueCount++;
                queued = true;
            }
        }
        if (!queued) {
            if (Modbus::isBroadcastId(request.slaveId)) return; // No response to a broadcast
            Modbus::Frame exception;
            Modbus::makeException(request, exception, Modbus::SLAVE_DEVICE_BUSY);
            slaveInterface->sendFrame(exception, upstreamId, nullptr, nullptr);
            return;
        }
        pump();
    }

    /* @brief Forward the queued requests to the master side, one at a time
     * @note Called on every event that may let the next one go: a request queued, a TX result,
     *       a response, a timeout. One task pumps at a time (_pumping): the others return, and the
     *       pumping task checks the state again before it stops (the check & the stop are done in
     *       the same critical section): no event is missed, and no recursion on a synchronous TX
     *       failure (its result only updates the state)
     * @note Not while a request waits for its response, nor until the TX result of the previous
     *       one came back (a late TX failure would close the newer request)
     * @note The oldest request stays in place while it's sent (only the pumping task removes it):
     *       sendFrame() is called outside the mutex
     */
    void pump() {
        _pendingMutex.lock();
        if (_pumping) {
            _pendingMutex.unlock();
            return;
        }
        _pumping = true;
        while (!_stopping && !_pendingActive && !_txPending && _queueCount > 0) {
            QueuedRequest& head = _queue[_queueHead];
            const bool broadcast = Modbus::isBroadcastId(head.frame.slaveId);

            // A request whose requester can't get the answer anymore (e.g. connection lost) isn't
            // forwarded. A broadcast always is: no answer expected (its transaction is already closed)
            if (!broadcast) {
                const uint32_t upstreamId = head.upstreamId;
                _pendingMutex.unlock(); // The slave interface's locks aren't taken under this one
                const bool open = slaveInterface->isExchangeOpen(upstreamId);
                _pendingMutex.lock();
                if (_stopping) break;
                if (!open) {
                    popQueue();
                    continue;
                }
            }

            // The master side's exchange is claimed before the timer is armed: a timeout can release it
            const uint32_t downstreamId = masterInterface->claimExchange(this);
            if (downstreamId == 0) { // Held by another requester
                replyAndPop(Modbus::GATEWAY_PATH_UNAVAILABLE);
                continue;
            }
            const uint32_t startMs = TIME_MS(); // Before the timer is armed: it can't expire earlier
            if (!broadcast && xTimerReset(_timer, 0) != pdPASS) {
                // No timeout guarantee: not forwarded, the requester can retry
                masterInterface->release(downstreamId, false);
                replyAndPop(Modbus::SLAVE_DEVICE_BUSY);
                continue;
            }
            _pending = Modbus::FrameMeta(head.frame);
            _pendingUpstreamId = head.upstreamId;
            _pendingDownstreamId = downstreamId;
            _pendingBroadcast = broadcast;
            _pendingStartMs = startMs;
            _pendingActive = true;
            _txPending = true;

            // The TX result comes through the callback, once per sendFrame() (synchronously or not)
            _pendingMutex.unlock();
            masterInterface->sendFrame(head.frame, downstreamId, [](ModbusInterface::IInterface::Result result, void* ctx) {
                static_cast<Bridge*>(ctx)->onTxResult(result, Modbus::GATEWAY_PATH_UNAVAILABLE);
            }, this);
            _pendingMutex.lock();
            if (!_stopping) popQueue(); // The destruction dropped the queue meanwhile
        }
        _pumping = false;
        _pendingMutex.unlock();
    }

    /* @brief Remove the oldest queued request (caller holds _pendingMutex) */
    void popQueue() {
        _queueHead = (_queueHead + 1) % QUEUE_SIZE;
        _queueCount--;
    }

    /* @brief Answer the oldest queued request with an exception & remove it (nothing for a broadcast)
     * @note Caller holds _pendingMutex: released while sending, taken again before returning. The
     *       answer is built first: the slot may be reused by a new request meanwhile
     */
    void replyAndPop(Modbus::ExceptionCode ec) {
        QueuedRequest& head = _queue[_queueHead];
        const bool broadcast = Modbus::isBroadcastId(head.frame.slaveId);
        Modbus::Frame exception;
        if (!broadcast) Modbus::makeException(head.frame, exception, ec);
        const uint32_t upstreamId = head.upstreamId;
        popQueue();
        if (broadcast) return;
        _pendingMutex.unlock();
        Modbus::Debug::LOG_MSGF("Bridge: replying exception %s", Modbus::toString(ec));
        slaveInterface->sendFrame(exception, upstreamId, nullptr, nullptr);
        _pendingMutex.lock();
    }

    /* @brief TX result of the forwarded request: a failure closes it with an exception
     * @note No request is admitted until it came back: the pending request, if any, is its own
     * @note A broadcast ends here, sent or not (no exception: no response to a broadcast)
     */
    void onTxResult(ModbusInterface::IInterface::Result result, Modbus::ExceptionCode ec) {
        Modbus::Frame exception;
        uint32_t upstreamId = 0;
        bool reply = false;
        {
            Lock guard(_pendingMutex);
            _txPending = false;
            if (!_pendingActive) {
                // Closed before its TX result (e.g. timeout): its exchange was released then
            } else if (_pendingBroadcast) {
                _pendingActive = false;
                masterInterface->release(_pendingDownstreamId, false);
            } else if (result != ModbusInterface::IInterface::SUCCESS) {
                reply = closePendingLocked(ec, exception, upstreamId, false);
            }
        }
        if (reply) {
            Modbus::Debug::LOG_MSGF("Bridge: replying exception %s", Modbus::toString(ec));
            slaveInterface->sendFrame(exception, upstreamId, nullptr, nullptr);
        }
        pump(); // The next request may go
    }

    /* @brief Forward a response from the master side to the slave side
     * @param exchangeId The exchange the response was delivered with (the forwarded request's)
     * @note Matched to the pending request by its exchange, slave ID & FC (RTU has no transaction ID):
     *       a late or unsolicited response is dropped, unless a request to the same slave & FC
     *       is pending, which takes it as its answer
     * @note Not before the TX result of the pending request was notified: until then, the frame
     *       answers an earlier one
     * @note A read response that doesn't carry the requested quantity is replaced by a
     *       GATEWAY_TARGET_DEVICE_FAILED_TO_RESPOND exception
     */
    void forwardResponse(const Modbus::Frame& response, uint32_t exchangeId) {
        Modbus::Frame exception;
        bool valid;
        uint32_t upstreamId = 0;
        {
            Lock guard(_pendingMutex);
            if (!_pendingActive || _pendingBroadcast || _txPending || exchangeId != _pendingDownstreamId ||
                response.slaveId != _pending.slaveId || response.fc != _pending.fc) {
                Modbus::Debug::LOG_MSG("Bridge: dropping unexpected or late response");
                return;
            }
            valid = Modbus::hasRequestedCount(_pending, response);
            if (valid) {
                _pendingActive = false;
                upstreamId = _pendingUpstreamId;
                masterInterface->release(_pendingDownstreamId, false);
            } else {
                closePendingLocked(Modbus::GATEWAY_TARGET_DEVICE_FAILED_TO_RESPOND, exception, upstreamId, false);
            }
        }
        // The timer isn't stopped: its callback finds no expired request (stopping it here could
        // cancel the timer of a request forwarded meanwhile)
        if (!valid) {
            Modbus::Debug::LOG_MSG("Bridge: response quantity doesn't match the request, replying exception");
            slaveInterface->sendFrame(exception, upstreamId, nullptr, nullptr);
        } else {
            slaveInterface->sendFrame(response, upstreamId, nullptr, nullptr);
        }
        pump(); // The next request may go
    }

    /* @brief Timer callback: the device behind the bridge didn't answer in time */
    static void timeoutCallback(TimerHandle_t timer) {
        auto* self = static_cast<Bridge*>(pvTimerGetTimerID(timer));
        if (self->closePendingWithException(Modbus::GATEWAY_TARGET_DEVICE_FAILED_TO_RESPOND, true)) {
            self->pump(); // The next request may go (once the TX result of this one is back)
        }
    }

    /* @brief Close the pending request (if any) by replying an exception to the slave side
     * @param onTimeout Called by the timer: only close the request if its timeout has elapsed (a
     *        late timer event must not expire a newer request)
     * @return True if a pending request was closed
     * @note The master side is released (what's left aborted) under the mutex: before a newer
     *       request can be forwarded
     */
    bool closePendingWithException(Modbus::ExceptionCode ec, bool onTimeout = false) {
        Modbus::Frame exception;
        uint32_t upstreamId = 0;
        {
            Lock guard(_pendingMutex);
            if (!_pendingActive || _pendingBroadcast) return false; // Already answered, or a broadcast (no timeout)
            if (onTimeout && TIME_MS() - _pendingStartMs < _timeoutMs) return false;
            closePendingLocked(ec, exception, upstreamId, onTimeout); // Releases the transaction (aborted on timeout)
        }
        Modbus::Debug::LOG_MSGF("Bridge: replying exception %s", Modbus::toString(ec));
        slaveInterface->sendFrame(exception, upstreamId, nullptr, nullptr);
        return true;
    }

    /* @brief Close the pending request (if any) & build its exception response
     * @param upstreamId Set to the exchange the exception answers (slave side)
     * @param abort True if the request is given up (timeout): what's left of it is aborted
     * @note Caller holds _pendingMutex, and sends the exception after releasing it
     * @return True if a pending request was closed
     */
    bool closePendingLocked(Modbus::ExceptionCode ec, Modbus::Frame& exception, uint32_t& upstreamId, bool abort) {
        if (!_pendingActive) return false;
        _pendingActive = false;
        upstreamId = _pendingUpstreamId;
        masterInterface->release(_pendingDownstreamId, abort); // Non-blocking
        exception.clear();
        exception.type = Modbus::RESPONSE;
        exception.fc = _pending.fc;
        exception.slaveId = _pending.slaveId;
        exception.regAddress = _pending.regAddress;
        exception.regCount = _pending.regCount;
        exception.exceptionCode = ec;
        return true;
    }

}; // class Bridge

} // namespace Modbus
