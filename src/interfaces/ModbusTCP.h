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
    // Must be >= Modbus::Client::DEFAULT_REQUEST_TIMEOUT_MS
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
    // Safety timeout - much longer than client timeout for emergency cleanup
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
        uint32_t exchangeId = 0; // Client: exchange of the request

        void set(int socketNum, uint32_t connId, uint16_t tid, uint32_t exchangeId = 0) { startMs=TIME_MS(); this->socketNum=socketNum; this->connId=connId; this->tid=tid; this->exchangeId=exchangeId; active=1; }
        void clear() { active=0; socketNum=-1; connId=0; startMs=0; tid=0; exchangeId=0; }
    };

    /* @brief Stores the current transmission data context
    * @note This structs only holds the metadata of the current transmission, not the data itself
    *       which is stored in _txBuffer
    */
    struct TxCtx {
        uint16_t tid = 0;
        int destSock = -1;
        bool isBroadcast = false;
        TxResultCallback txCallback = nullptr;
        void* ctx = nullptr;
        uint32_t exchangeId = 0; // Client: exchange of the request (not sent once it ended)
        uint32_t connId = 0;     // Server: connection of the transaction being answered

        void set(uint16_t tid, int socketNum, bool isBroadcast = false, TxResultCallback txCallback = nullptr, void* ctx = nullptr) { 
            this->tid = tid; 
            this->destSock = socketNum; 
            this->isBroadcast = isBroadcast; 
            this->txCallback = txCallback;
            this->ctx = ctx;
        }
        void clear() { 
            tid=0;
            destSock=-1;
            isBroadcast=false;
            txCallback=nullptr;
            ctx=nullptr;
            exchangeId=0;
            connId=0;
        }
    };

    // ===================================================================================
    // CONSTRUCTOR & PUBLIC METHODS
    // ===================================================================================

    explicit TCP(ModbusHAL::TCP& hal, Modbus::Role role);
    virtual ~TCP();

    Result begin() override;
    Result sendFrame(const Modbus::Frame &frame, uint32_t exchangeId, TxResultCallback txCallback, void* ctx) override;
    bool isReady() override;
    void abortCurrentTransaction() override;
    void waitTxCallbackDone(void* ctx) override;
    TaskHandle_t getRxTxTaskHandle();

private:
    // ===================================================================================
    // PRIVATE MEMBERS
    // ===================================================================================

    // TCP communication
    ModbusHAL::TCP& _tcpHAL;
    std::atomic<uint32_t> _isInitialized{0}; // Read by the rxTxTask & the API callers

    // Data buffers & protection
    std::array<uint8_t, ModbusCodec::TCP::MAX_FRAME_SIZE> _rxBuf;
    ByteBuffer _rxBuffer; // Linked to _rxBuf
    std::array<uint8_t, ModbusCodec::TCP::MAX_FRAME_SIZE> _txBuf;
    ByteBuffer _txBuffer; // Linked to _txBuf
    TxCtx _txCtx; // Stores the current TX data context
    TxResultCallback _txCbFn = nullptr; // TX callback being called (slot already free) & its context,
    void* _txCbCtx = nullptr;           // under _txMutex
    Mutex _txMutex; // Protects access to _txBuffer & _txCtx
    Mutex _controlMutex; // Fences abortCurrentTransaction() against destruction (held for a few us only)

    // Transaction management
    TransactionCtx _currentTransaction; // IMPORTANT: must ONLY be written from rxTxTask context!
    uint16_t _lastOutgoingTid = 0; // Client TID counter, independent from _currentTransaction (written under _txMutex)

    // Data processing
    // _rxEventQueue: receives RX events from HAL (only the handle, belongs to HAL layer)
    QueueHandle_t _rxEventQueue = nullptr;
    // _txRequestQueue: just a dummy signaling queue so that we can use xQueueSet 
    // to wait for both RX and TX without wasting CPU
    StaticQueue_t _txRequestQueueBuffer;
    alignas(4) uint8_t _txRequestQueueStorage[1 * sizeof(void*)];
    QueueHandle_t _txRequestQueue = nullptr;
    // _txnControlQueue: only rxTxTask terminates transaction through this queue
    StaticQueue_t _txnControlQueueBuffer;
    alignas(4) uint8_t _txnControlQueueStorage[1 * sizeof(void*)];
    QueueHandle_t _txnControlQueue = nullptr;
    // _eventQueueSet: Combines TX event queue + HAL event queue + Txn control queue
    QueueSetHandle_t _eventQueueSet = nullptr;
    bool _rxQueueInSet = false;      // Set membership, for cleanup
    bool _txQueueInSet = false;
    bool _controlQueueInSet = false;

    // ===================================================================================
    // PRIVATE METHODS
    // ===================================================================================

    // Lifecycle management
    void beginCleanup();
    void killRxTxTask();
    
    // RX frame processing
    Result processReceivedFrame(const ByteBuffer& frameBytes, int socketNum, uint32_t connId);
    Result handleDecodedFrame(const Modbus::Frame& frame, int socketNum, uint32_t connId, uint16_t transactionId);
    Result fetchSocketData(int socketNum, ByteBuffer& rcvBuf, uint16_t& rcvTid, uint32_t& connId);

    // TX frame processing
    Result handleTxRequest();

    // Transaction management
    uint16_t getNextOutgoingTransactionId();
    bool beginTransaction(int socketNum, uint32_t connId, uint16_t transactionId, uint32_t exchangeId);
    void endTransaction();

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