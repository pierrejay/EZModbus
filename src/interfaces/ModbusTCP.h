/**
 * @file ModbusTCP.h
 * @brief Modbus TCP class header
 */

#pragma once

#include "core/ModbusCore.h"
#include "core/ModbusCodec.hpp"
#include "interfaces/ModbusInterface.hpp"
#include "utils/ModbusDebug.hpp"
#include "drivers/ModbusHAL_TCP.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"

#ifndef EZMODBUS_TCP_TXN_SAFETY_TIMEOUT // TCP transaction safety timeout (ms)
    #define EZMODBUS_TCP_TXN_SAFETY_TIMEOUT 5000
#endif

#ifndef EZMODBUS_TCP_RXTX_TASK_STACK_SIZE // TCP RX/TX task stack size (bytes)
    #ifdef EZMODBUS_DEBUG
        #define EZMODBUS_TCP_RXTX_TASK_STACK_SIZE 6144
    #else
        #define EZMODBUS_TCP_RXTX_TASK_STACK_SIZE 4096
    #endif
#endif

namespace ModbusInterface {

class TCP : public IInterface {
public:

    // ===================================================================================
    // CONSTANTS
    // ===================================================================================

    static constexpr uint32_t RX_ASSEMBLY_TIMEOUT_MS = 250; // Covers peers sending header & PDU separately (Nagle + delayed ACK)
    static constexpr uint32_t RXTX_QUEUE_CHECK_TIMEOUT_MS = 100; // Added for task management
    // Maximum lifetime of an unanswered server transaction
    static constexpr uint32_t TCP_TRANSACTION_SAFETY_TIMEOUT_MS = (uint32_t)EZMODBUS_TCP_TXN_SAFETY_TIMEOUT;

    // Tasks stack sizes (higher for debug to let room for the printf/hexdump buffers)
    static constexpr uint32_t RXTX_TASK_STACK_SIZE = (uint32_t)EZMODBUS_TCP_RXTX_TASK_STACK_SIZE;

    // ===================================================================================
    // DATA STRUCTURES
    // ===================================================================================

    /* @brief Stores the current transaction context
     * @note Written by the interface task under _txMutex: sendFrame() reads it under the same lock
     */
    struct TransactionCtx {
        std::atomic<uint32_t> active{0}; // Also read by other tasks (isReady())
        uint32_t startMs = 0;
        int socketNum = -1;
        uint32_t connId = 0; // HAL connection ID: the socket number alone may be reused by a new connection
        uint16_t tid = 0;
        uint32_t exchangeId = 0; // Server request ID
        bool responseQueued = false; // Server: its response waits to be sent (one per transaction)

        Modbus::RequestStatus* watched = nullptr;
        void revoke() {
            if (watched) watched->revoke(exchangeId);
            watched = nullptr;
        }

        void set(int socketNum, uint32_t connId, uint16_t tid, uint32_t exchangeId = 0) { startMs=TIME_MS(); this->socketNum=socketNum; this->connId=connId; this->tid=tid; this->exchangeId=exchangeId; responseQueued=false; active=1; }
        void clear() { revoke(); active=0; socketNum=-1; connId=0; startMs=0; tid=0; exchangeId=0; responseQueued=false; }
    };

    /* @brief Stores the metadata of a frame waiting to be sent (its bytes are in its TxSlot)
    */
    struct TxCtx {
        int destSock = -1;
        TxResultCallback txCallback = nullptr;
        void* ctx = nullptr;
        uint32_t exchangeId = 0;
        uint32_t connId = 0;
        void clear() { *this = {}; }
    };

    /* @brief A frame waiting to be sent: its bytes & metadata
     * @note Server: one per connection (responses to several clients); client: one
     */
    struct TxSlot {
        std::array<uint8_t, ModbusCodec::TCP::MAX_FRAME_SIZE> buf;
        ByteBuffer bytes{buf.data(), buf.size()};
        TxCtx ctx;
    };
    static constexpr size_t TX_SLOTS = ModbusHAL::TCP::MAX_ACTIVE_SOCKETS;

    // ===================================================================================
    // CONSTRUCTOR & PUBLIC METHODS
    // ===================================================================================

    explicit TCP(ModbusHAL::TCP& hal, Modbus::Role role, uint32_t responseMs = EZMODBUS_RESPONSE_TIMEOUT_MS);
    virtual ~TCP();

    Result begin() override;
    Result sendFrame(const Modbus::Frame &frame, uint32_t exchangeId, TxResultCallback txCallback, void* ctx) override;
    bool isReady() override;
    void waitTxCallbackDone(void* ctx) override;
    bool isExchangeOpen(uint32_t exchangeId) override;
    // From a server RX callback only. The HAL must outlive the returned token.
    Modbus::RequestToken watchExchange(uint32_t exchangeId) override;
    TaskHandle_t getRxTxTaskHandle() override;

private:
    // ===================================================================================
    // PRIVATE MEMBERS
    // ===================================================================================

    void wakeExchange() override;
    TickType_t pollExchange(TickType_t maxSleep);
    bool matchesTransaction(int sock, uint32_t connId, uint16_t tid) const;

    // TCP communication
    ModbusHAL::TCP& _tcpHAL;
    std::atomic<uint32_t> _isInitialized{0}; // Read by the rxTxTask & the API callers

    // Data buffers & protection
    std::array<uint8_t, ModbusCodec::TCP::MAX_FRAME_SIZE> _rxBuf;
    ByteBuffer _rxBuffer; // Linked to _rxBuf
    TxSlot _txSlots[TX_SLOTS]; // Frames waiting to be sent, in order (the first one may be in flight)
    size_t _txHead = 0;        // Oldest frame
    size_t _txCount = 0;       // Frames waiting
    TxResultCallback _txCbFn = nullptr; // TX callback being called (slot already free) & its context,
    void* _txCbCtx = nullptr;           // under _txMutex
    Mutex _txMutex; // Protects access to the TX slots

    // Transaction management
    TransactionCtx _currentTransaction; // Client. IMPORTANT: must ONLY be written from rxTxTask context!
    TransactionCtx _serverTxns[TX_SLOTS]; // Server: one per connection (written by rxTxTask, under _txMutex)
    uint32_t _lastServerExchangeId = 0;   // Server: last exchange ID given to a request (rxTxTask)
    uint16_t _lastOutgoingTid = 0; // Client TID counter, independent from _currentTransaction

    // Data processing
    // _rxEventQueue: receives RX events from HAL (only the handle, belongs to HAL layer)
    QueueHandle_t _rxEventQueue = nullptr;
    // _txRequestQueue: just a dummy signaling queue so that we can use xQueueSet 
    // to wait for both RX and TX without wasting CPU
    StaticQueue_t _txRequestQueueBuffer;
    alignas(4) uint8_t _txRequestQueueStorage[1 * sizeof(void*)];
    QueueHandle_t _txRequestQueue = nullptr;
    QueueSetHandle_t _eventQueueSet = nullptr;
    bool _rxQueueInSet = false;      // Set membership, for cleanup
    bool _txQueueInSet = false;

    // ===================================================================================
    // PRIVATE METHODS
    // ===================================================================================

    // Lifecycle management
    void beginCleanup();
    void killRxTxTask();
    
    // RX frame processing
    Result processReceivedFrame(const ByteBuffer& frameBytes, int socketNum, uint32_t connId);
    Result handleDecodedFrame(Modbus::Frame& frame, int socketNum, uint32_t connId, uint16_t transactionId);
    Result fetchSocketData(int socketNum, ByteBuffer& rcvBuf, uint16_t& rcvTid, uint32_t& connId);

    // TX frame processing
    Result handleTxRequest();

    // TX slots (under _txMutex)
    TxSlot& txHead() { return _txSlots[_txHead]; }
    void popTxHead();

    // Transaction management
    uint16_t getNextOutgoingTransactionId();
    bool beginServerTransaction(int socketNum, uint32_t connId, uint16_t transactionId, uint32_t& exchangeId);
    void endServerTransaction(uint32_t exchangeId);
    void purgeClosedConnections();
    TransactionCtx* findServerTransaction(uint32_t exchangeId);

    // ===================================================================================
    // TASKS
    // ===================================================================================

    static void rxTxTask(void* tcp);
    StaticTask_t _rxTxTaskBuffer;
    StackType_t _rxTxTaskStack[RXTX_TASK_STACK_SIZE];
    TaskHandle_t _rxTxTaskHandle;
    std::atomic<uint32_t> _rxTxTaskParked{0}; // Set by the task once it no longer uses this object (see killRxTxTask())

};

} // namespace ModbusInterface