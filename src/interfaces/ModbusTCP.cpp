/**
 * @file ModbusTCP.cpp
 * @brief Implementation of the ModbusTCP class
 */

#include "ModbusTCP.h"

namespace ModbusInterface {

// ===================================================================================
// PUBLIC METHODS
// ===================================================================================

TCP::TCP(ModbusHAL::TCP& hal, Modbus::Role role, uint32_t responseMs)
    : IInterface(responseMs),
      _tcpHAL(hal),
      _rxBuffer(_rxBuf.data(), _rxBuf.size()),
      _currentTransaction(),
      _rxTxTaskHandle(nullptr)
{
    _role = role;
    _extendedSlaveIds = true; // TCP Unit IDs: 0-255

    if (role == Modbus::CLIENT) {
        Modbus::Debug::LOG_MSG("ModbusInterface::TCP (Client) created – connect HAL before calling begin()");
    } else {
        _catchAllSlaveIds = true; // serveur : accepte tout UID
        Modbus::Debug::LOG_MSG("ModbusInterface::TCP (Server) created – make sure HAL is listening before calling begin()");
    }
}

TCP::~TCP() {
    if (_isInitialized) {
        _isInitialized = false;
        killRxTxTask();
    }

    // Wait for in-flight API calls posting into our queues: the next ones see !_isInitialized.
    // Nothing can post into them anymore, so that they can be detached from the set in one go.
    { Lock guard(_txMutex); }      // sendFrame()

    for (auto& txn : _serverTxns) txn.revoke();
    // Delete the FreeRTOS objects created in begin()
    beginCleanup();
}

/* @brief Initialize the ModbusTCP interface.
 * @return SUCCESS if the interface has been initialized
 * @note Launches the rxTxTask in a dedicated thread
 */
TCP::Result TCP::begin() {
    if (_isInitialized) return Success();
    // FreeRTOS asserts on unsupported memory (e.g. a TCB in PSRAM).
    if (!portVALID_TCB_MEM(&_rxTxTaskBuffer) || !portVALID_STACK_MEM(_rxTxTaskStack))
        return Error(ERR_INIT_FAILED, "invalid static task memory");

    if (_tcpHAL.getMode() == ModbusHAL::TCP::CfgMode::UNINIT) {
        return Error(ERR_INIT_FAILED, "HAL not initialized");
    }

    if (_role == Modbus::CLIENT) {
        if (_tcpHAL.getMode() != ModbusHAL::TCP::CfgMode::CLIENT) {
            return Error(ERR_INVALID_ROLE, "wrong HAL type, needs a client");
        }
        if (!_tcpHAL.isClientConnected()) {
            Modbus::Debug::LOG_MSG("HAL not yet connected to remote server");
        } else {
            Modbus::Debug::LOG_MSG("HAL connected to remote server");
        }
    } else { // _role == Modbus::SERVER
        if (_tcpHAL.getMode() != ModbusHAL::TCP::CfgMode::SERVER) {
            return Error(ERR_INVALID_ROLE, "wrong HAL type, needs a server");
        }
        if (!_tcpHAL.isServerRunning()) {
            return Error(ERR_INIT_FAILED, "HAL server not running");
        } else {
            Modbus::Debug::LOG_MSG("HAL server running");
        }
    }

    // Get HAL RX queue
    _rxEventQueue = _tcpHAL.getRxQueueHandle();
    if (!_rxEventQueue) {
        return Error(ERR_INIT_FAILED, "HAL RX queue not available");
    }

    // Create TX request queue (size 1)
    _txRequestQueue = xQueueCreateStatic(1, sizeof(void*), _txRequestQueueStorage, &_txRequestQueueBuffer);
    if (!_txRequestQueue) {
        _rxEventQueue = nullptr;
        return Error(ERR_INIT_FAILED, "failed to create TX queue");
    }

    // Create QueueSet
    size_t setSize = ModbusHAL::TCP::RX_QUEUE_SIZE + 1;
    _eventQueueSet = xQueueCreateSet(setSize);
    if (!_eventQueueSet) {
        beginCleanup();
        return Error(ERR_INIT_FAILED, "failed to create QueueSet");
    }

    // Add queues to QueueSet (the HAL adds its RX queue itself, as it owns its producer)
    if (!_tcpHAL.attachRxQueue(_eventQueueSet)) {
        beginCleanup();
        return Error(ERR_INIT_FAILED, "failed to add HAL RX queue to set");
    }
    _rxQueueInSet = true;
    if (xQueueAddToSet(_txRequestQueue, _eventQueueSet) != pdPASS) {
        beginCleanup();
        return Error(ERR_INIT_FAILED, "failed to add TX queue to set");
    }
    _txQueueInSet = true;
    // Clear buffers
    _rxBuffer.clear();
    for (auto& slot : _txSlots) {
        slot.bytes.clear();
        slot.ctx.clear();
    }
    _txHead = 0;
    _txCount = 0;
    for (auto& txn : _serverTxns) txn.clear();

    _isInitialized = true; // Needed for the task not to terminate prematurely

    // Create the RX/TX task
    _rxTxTaskParked = 0;
    _rxTxTaskHandle = xTaskCreateStatic(
        /*pxTaskCode*/      rxTxTask,
        /*pcName*/          "ModbusTCP_RxTxTask",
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
        return Error(ERR_INIT_FAILED, "failed to create poll task");
    }
    
    Modbus::Debug::LOG_MSGF("ModbusTCP Interface ready. Role: %s", (_role == Modbus::CLIENT ? "CLIENT" : "SERVER"));
    
    return Success();
}

TCP::Result TCP::sendFrame(const Modbus::Frame& frame, uint32_t exchangeId) {
    if (!_isInitialized) return Error(ERR_NOT_INITIALIZED);
    if (_role != Modbus::SERVER || frame.type != Modbus::RESPONSE)
        return Error(ERR_INVALID_MSG_TYPE, "sendFrame is for server responses");

    Lock guard(_txMutex);
    if (!_isInitialized) return Error(ERR_NOT_INITIALIZED);
    auto* txn = findServerTransaction(exchangeId);
    if (!txn || txn->responseQueued) return Error(ERR_SEND_FAILED, "transaction closed or answered");
    if (_txCount >= TX_SLOTS) return Error(ERR_BUSY, "TX already in progress");

    auto& slot = _txSlots[(_txHead + _txCount) % TX_SLOTS];
    if (ModbusCodec::TCP::encode(frame, slot.bytes, txn->tid) != ModbusCodec::SUCCESS) {
        slot.bytes.clear();
        txn->clear(); // Release this connection immediately, even when no reply is queued.
        return Error(ERR_INVALID_FRAME, "encoding failed");
    }

    slot.ctx = {txn->socketNum, exchangeId, txn->connId};
    _txCount++;
    txn->revoke();
    txn->responseQueued = true;
    wakeExchange();
    return Success();
}

/* @brief Server side: check that the request of an exchange can still be answered
 * @param exchangeId The ID the request was received with
 * @return True if its transaction is open, not answered yet, & its connection alive (the HAL is
 *         queried outside _txMutex)
 * @note Client side: true (no server transactions)
 */
bool TCP::isExchangeOpen(uint32_t exchangeId) {
    if (_role != Modbus::SERVER) return true;
    int socketNum;
    uint32_t connId;
    {
        Lock guard(_txMutex);
        TransactionCtx* txn = findServerTransaction(exchangeId);
        if (!txn || txn->responseQueued) return false; // Closed, or already answered
        socketNum = txn->socketNum;
        connId = txn->connId;
    }
    return _tcpHAL.isConnectionAlive(socketNum, connId);
}

Modbus::RequestToken TCP::watchExchange(uint32_t id) {
    static Modbus::RequestStatus expired;
    const Modbus::RequestToken closed{&expired, 0};
    if (_role != Modbus::SERVER || xTaskGetCurrentTaskHandle() != _rxTxTaskHandle) return closed;
    TransactionCtx* txn;
    int socketNum;
    uint32_t connId;
    {
        Lock guard(_txMutex);
        txn = findServerTransaction(id);
        if (!txn || txn->responseQueued) return closed;
        if (txn->watched) return {txn->watched, id};
        socketNum = txn->socketNum;
        connId = txn->connId;
    }
    // A reply can be queued or rejected while the HAL checks the connection.
    auto* source = _tcpHAL.watchRequest(socketNum, connId, id);
    if (!source) return closed;
    Lock guard(_txMutex);
    if (findServerTransaction(id) != txn || txn->responseQueued) {
        source->revoke(id);
        return closed;
    }
    txn->watched = source;
    return {source, id};
}

/* @brief Get the handle of the poll task.
 * @return The handle of the poll task.
 */
TaskHandle_t TCP::getRxTxTaskHandle() {
    return _rxTxTaskHandle;
}

// ===================================================================================
// PRIVATE METHODS
// ===================================================================================

/* @brief Clean up resources initialized in begin()
 * @note Called when the interface is destroyed or begin() fails
 */
void TCP::beginCleanup() {
    // Clean up resources in reverse order of creation
    if (_eventQueueSet) {
        // Queues can only be removed from a set while empty. Nothing posts into ours anymore
        // (task joined, API calls fenced) and the HAL detaches its RX queue under its own mutex:
        // each queue is emptied & removed in one go.
        if (_txQueueInSet) {
            xQueueReset(_txRequestQueue);
            _txQueueInSet = (xQueueRemoveFromSet(_txRequestQueue, _eventQueueSet) != pdPASS);
        }
        if (_rxQueueInSet) _rxQueueInSet = !_tcpHAL.detachRxQueue(_eventQueueSet);
        if (!_txQueueInSet && !_rxQueueInSet) {
            vQueueDelete(_eventQueueSet);
        } else {
            // Not expected (a producer bypassed the fences): never delete a set still referenced
            Modbus::Debug::LOG_MSG("Failed to detach queues from QueueSet, leaking it");
        }
        _eventQueueSet = nullptr;
    }
    
    if (_txRequestQueue) {
        vQueueDelete(_txRequestQueue);
        _txRequestQueue = nullptr;
    }

    // Do not delete HAL RX queue as it belongs to _tcpHAL
}

/* @brief Kill the RX/TX task
 * @note Called when the interface is destroyed
 * @note Waits for the task to finish its current work (e.g. an RX assembly or a send),
 *       then deletes it. A static task must not self-delete: its TCB & stack (members
 *       of this object) stay referenced until the idle task cleans it up.
 */
void TCP::killRxTxTask() {
    if (!_rxTxTaskHandle) return;
    if (_txRequestQueue) {
        // Send a dummy signal to wake up the task so it can check _isInitialized
        void* dummy_ptr = this;
        xQueueSend(_txRequestQueue, &dummy_ptr, 0);
    }
    while (!_rxTxTaskParked || eTaskGetState(_rxTxTaskHandle) != eSuspended) {
        vTaskDelay(1);
    }
    vTaskDelete(_rxTxTaskHandle);
    _rxTxTaskHandle = nullptr;
}

/* @brief Process a raw frame received from the HAL
 * @param frameBytes The frame to process
 * @param socketNum The socket number
 * @return SUCCESS if the frame has been decoded & handled, an error otherwise
 * @note This method is called by the rxTxTask exclusively
 */
TCP::Result TCP::processReceivedFrame(const ByteBuffer& frameBytes, int socketNum, uint32_t connId) {
    if (frameBytes.empty()) {
        return Error(ERR_INVALID_FRAME, "empty frame");
    }

    Modbus::Frame decodedFrame;
    Modbus::MsgType msgType = (_role == Modbus::CLIENT) ? Modbus::RESPONSE : Modbus::REQUEST;

    auto decRes = ModbusCodec::TCP::decode(frameBytes, decodedFrame, msgType);
    // Let the exchange match this reply and report ERR_INVALID_RESPONSE instead of timing out.
    if (decRes != ModbusCodec::SUCCESS &&
        !(msgType == Modbus::RESPONSE && decRes == ModbusCodec::ERR_INVALID_REG_COUNT)) {
        // Server: a request we can't decode may still call for an exception (e.g. unsupported
        // function code): hand it to the application, which answers it
        // (MBAP validity & minimum size are guaranteed by fetchSocketData())
        if (_role != Modbus::SERVER ||
            !ModbusCodec::makeRejectedRequest(decRes, frameBytes[6], frameBytes[7], decodedFrame)) {
            return Error(ERR_INVALID_FRAME, ModbusCodec::toString(decRes));
        }
        Modbus::Debug::LOG_MSGF("Malformed request (%s), answering exception", ModbusCodec::toString(decRes));
    }

    // Transaction ID = first 2 bytes of MBAP
    uint16_t tid = (static_cast<uint16_t>(frameBytes[0]) << 8) | frameBytes[1];

    return handleDecodedFrame(decodedFrame, socketNum, connId, tid);
}

/* @brief Handle a decoded frame received from the HAL
 * @param frame The decoded frame
 * @param socketNum The socket number
 * @param transactionId The transaction ID
 * @return SUCCESS if the frame has been handled, an error otherwise
 * @note This method is called by processReceivedFrame() exclusively
 */
TCP::Result TCP::handleDecodedFrame(Modbus::Frame& frame, int socketNum, uint32_t connId, uint16_t transactionId) {

    if (_role == Modbus::CLIENT) {
        // For a client, we expect an active transaction and we end it if everything matches
        if (matchesTransaction(socketNum, connId, transactionId)) {
            _exchanges.receive(frame, xTaskGetTickCount());
            return Success();
        }
        
        return Error(ERR_RX_FAILED, "received unexpected/mismatched TID or socket");
    } 
    
    if (_role == Modbus::SERVER) {
        // Start a new transaction: one per connection, the others are served meanwhile
        uint32_t exchangeId = 0;
        if (!beginServerTransaction(socketNum, connId, transactionId, exchangeId)) {
            // This connection's previous request isn't answered yet, or all transactions are in
            // use: the server is busy for it.
            if (frame.type == Modbus::REQUEST) {
                // Ultra-lightweight (9 bytes) exception response using builders defined in the codec layer
                std::array<uint8_t, ModbusCodec::TCP::EXCEPTION_FRAME_SIZE> respArr;
                ByteBuffer respBuf(respArr.data(), respArr.size());
                if (ModbusCodec::TCP::buildException(transactionId,
                                                      frame.slaveId,
                                                      frame.fc,
                                                      Modbus::SLAVE_DEVICE_BUSY,
                                                      respBuf)) {
                    if (!_tcpHAL.sendMsg(respBuf.data(), respBuf.size(), socketNum, nullptr, connId))
                        return Error(ERR_SEND_FAILED, "failed to send busy exception");
                    Modbus::Debug::LOG_MSG("Sent Slave Device Busy exception");
                }
            }

            // We only signal the busy state to the caller of this function
            return Error(ERR_BUSY, "server busy for this request");
        }

        Modbus::Debug::LOG_MSGF("Server received request with MBAP_TID: %d from socket %d", transactionId, socketNum);

        notifyCallbacks(frame, exchangeId);

        return Success();
    }

    return Error(ERR_INVALID_ROLE);
}

/* @brief Fetch data from a socket and put it into a RX buffer
 * @param socketNum The socket number
 * @param rcvBuf The buffer to store the received data
 * @param rcvTid The transaction ID
 * @return SUCCESS if the data has been fetched, an error otherwise
 * @note This method is called by the rxTxTask exclusively
 * @note Reads exactly one frame: the MBAP header first, then the length it announces.
 *       Any following frame stays in the socket and will be signaled again by the HAL.
 * @note If the frame is not complete within RX_ASSEMBLY_TIMEOUT_MS, or the header is
 *       invalid, the connection is closed: the stream position would otherwise be lost.
 */
TCP::Result TCP::fetchSocketData(int socketNum, ByteBuffer& rcvBuf, uint16_t& rcvTid, uint32_t& connId) {
    constexpr size_t MBAP_SIZE = ModbusCodec::TCP::MBAP_SIZE;
    constexpr size_t MIN_FRAME_SIZE = ModbusCodec::TCP::MIN_FRAME_SIZE;
    constexpr size_t MAX_FRAME_SIZE = ModbusCodec::TCP::MAX_FRAME_SIZE;

    if (rcvBuf.capacity() < MAX_FRAME_SIZE) {
        return Error(ERR_RX_FAILED, "buffer too small");
    }

    rcvBuf.clear();

    uint32_t t0 = TIME_MS();
    size_t frameLen = MBAP_SIZE; // Header first, updated once the header is complete
    connId = 0;

    while (true) {
        size_t currentSize = rcvBuf.size();
        rcvBuf.resize(frameLen); // Pre-reserve exactly what is missing
        // The whole frame must come from the same connection (the socket number may be reused)
        uint32_t readConnId = 0;
        size_t n = _tcpHAL.readSocketData(socketNum, rcvBuf.begin() + currentSize, frameLen - currentSize,
                                          connId, &readConnId);
        if (n != SIZE_MAX) connId = readConnId;

        if (n == SIZE_MAX) {
            rcvBuf.clear();
            return Error(ERR_RX_FAILED, "socket error/closed, aborting read");
        }

        rcvBuf.trim(currentSize + n);

        if (n == 0) {
            // No data on the first read: the data for this event has already been consumed
            if (currentSize == 0) {
                return Error(NODATA, "event data already consumed");
            }
            if (TIME_MS() - t0 >= RX_ASSEMBLY_TIMEOUT_MS) {
                rcvBuf.clear();
                _tcpHAL.closeConnection(socketNum, connId);
                return Error(ERR_RX_FAILED, "incomplete frame, connection closed");
            }
            // Keep the response deadline live during a fragmented read. Finish
            // assembling this ADU before allowing the next TX on the stream.
            if (_role == Modbus::CLIENT && _exchanges.waitingForReply())
                _exchanges.poll(xTaskGetTickCount(), 1);
            vTaskDelay(1); // Wait for the rest of the frame (1 tick: WAIT_MS(1) is 0 tick below 1 kHz)
            continue;
        }

        if (rcvBuf.size() < frameLen) continue;

        if (frameLen == MBAP_SIZE) {
            // Header complete: check it and read exactly the announced length
            uint16_t protocolId = (rcvBuf[2] << 8) | rcvBuf[3];
            uint16_t mbapLen = (rcvBuf[4] << 8) | rcvBuf[5];
            frameLen = 6 + mbapLen; // Expected total size (MBAP+PDU)
            if (protocolId != 0 || frameLen < MIN_FRAME_SIZE || frameLen > MAX_FRAME_SIZE) {
                rcvBuf.clear();
                _tcpHAL.closeConnection(socketNum, connId);
                return Error(ERR_RX_FAILED, "invalid MBAP header, connection closed");
            }
            continue;
        }

        rcvTid = (static_cast<uint16_t>(rcvBuf[0]) << 8) | rcvBuf[1];
        return Success();
    }
}

/* @brief Send the oldest queued server reply and free its slot even on failure. */
TCP::Result TCP::handleTxRequest() {
    TxCtx ctx;
    const uint8_t* payload;
    size_t len;
    {
        Lock guard(_txMutex);
        if (!_txCount) return SUCCESS;
        auto& slot = txHead();
        ctx = slot.ctx;
        payload = slot.bytes.data();
        len = slot.bytes.size();
    }

    // Only this task removes the head. Other producers can append during I/O.
    const bool sent = len && _tcpHAL.sendMsg(payload, len, ctx.destSock, nullptr, ctx.connId);
    {
        Lock guard(_txMutex);
        if (auto* txn = findServerTransaction(ctx.exchangeId)) txn->clear();
        popTxHead();
    }
    return sent ? SUCCESS : Error(ERR_SEND_FAILED, "TCP reply send failed");
}

/* @brief Free the oldest TX slot (its frame was sent or dropped)
 * @note Called under _txMutex
 */
void TCP::popTxHead() {
    TxSlot& slot = txHead();
    slot.bytes.clear();
    slot.ctx.clear();
    _txHead = (_txHead + 1) % TX_SLOTS;
    _txCount--;
}

void TCP::wakeExchange() {
    // The one-element signal queue coalesces concurrent submissions.
    void* signal = this;
    (void)xQueueSend(_txRequestQueue, &signal, 0);
}

/* @brief Server: open the transaction of a request received
 * @param exchangeId Set to the exchange ID the request is delivered (& answered) with
 * @return False if this connection's previous request isn't answered yet, or if all
 *         transactions are in use (BUSY)
 * @note A connection is identified by its socket & HAL connection ID (a socket may be reused)
 * @note IMPORTANT: must ONLY be called from rxTxTask context!
 */
bool TCP::beginServerTransaction(int socketNum, uint32_t connId, uint16_t transactionId, uint32_t& exchangeId) {
    purgeClosedConnections();
    Lock guard(_txMutex); // sendFrame() reads the transactions under it
    TransactionCtx* freeTxn = nullptr;
    for (auto& txn : _serverTxns) {
        if (txn.active && txn.socketNum == socketNum && txn.connId == connId) {
            Modbus::Debug::LOG_MSG("Transaction already in progress on this connection");
            return false;
        }
        if (!txn.active && !freeTxn) freeTxn = &txn;
    }
    if (!freeTxn) {
        Modbus::Debug::LOG_MSG("No transaction free");
        return false;
    }
    if (++_lastServerExchangeId == 0) _lastServerExchangeId = 1; // Wraps around, skipping 0
    exchangeId = _lastServerExchangeId;
    freeTxn->set(socketNum, connId, transactionId, exchangeId);
    Modbus::Debug::LOG_MSGF("Transaction started on socket: %d with TID: %d", socketNum, transactionId);
    return true;
}

/* @brief Server: free the transactions of connections closed meanwhile
 * @note The HAL closes a connection without telling the interface: without this, its transaction
 *       would hold an entry until the safety timeout, and a new client would get BUSY
 * @note The HAL is queried outside _txMutex (its lock may be held during a send); an entry is
 *       freed only if it's still the one seen dead, without a response queued (that response
 *       ends it, sent or not)
 * @note IMPORTANT: must ONLY be called from rxTxTask context!
 */
void TCP::purgeClosedConnections() {
    struct OpenTxn { uint32_t exchangeId; int socketNum; uint32_t connId; };
    OpenTxn open[TX_SLOTS];
    size_t count = 0;
    {
        Lock guard(_txMutex);
        for (const auto& txn : _serverTxns) {
            if (txn.active && !txn.responseQueued) open[count++] = { txn.exchangeId, txn.socketNum, txn.connId };
        }
    }
    for (size_t i = 0; i < count; i++) {
        if (_tcpHAL.isConnectionAlive(open[i].socketNum, open[i].connId)) continue;
        Lock guard(_txMutex);
        TransactionCtx* txn = findServerTransaction(open[i].exchangeId);
        if (txn && !txn->responseQueued) {
            Modbus::Debug::LOG_MSGF("Connection closed on socket %d, ending its transaction (TID: %d)", txn->socketNum, txn->tid);
            txn->clear();
        }
    }
}

/* @brief Server: the open transaction of an exchange, nullptr if none
 * @note Called under _txMutex
 */
TCP::TransactionCtx* TCP::findServerTransaction(uint32_t exchangeId) {
    if (exchangeId == 0) return nullptr;
    for (auto& txn : _serverTxns) {
        if (txn.active && txn.exchangeId == exchangeId) return &txn;
    }
    return nullptr;
}

// The counter belongs to the connection owner, never to an Exchange.
// Called exclusively by the interface task.
uint16_t TCP::getNextOutgoingTransactionId() {
    if (_lastOutgoingTid == 0xFFFF) _lastOutgoingTid = 0;
    return ++_lastOutgoingTid;
}

bool TCP::matchesTransaction(int sock, uint32_t connId, uint16_t tid) const {
    return _currentTransaction.active && _currentTransaction.socketNum == sock &&
           _currentTransaction.connId == connId && _currentTransaction.tid == tid;
}

// Only the interface task runs this path. Use the existing TX storage and
// transaction identity. Never borrow the requester's frame during socket I/O.
TickType_t TCP::pollExchange(TickType_t maxSleep) {
    auto& queue = _exchanges;
    if (_currentTransaction.active && queue.waitingForReply() &&
        !_tcpHAL.isConnectionAlive(_currentTransaction.socketNum, _currentTransaction.connId))
        queue.connectionLost();
    const auto sleep = queue.poll(xTaskGetTickCount(), maxSleep);
    if (_currentTransaction.active && !queue.waitingForReply()) _currentTransaction.clear();
    if (sleep) return sleep;

    auto& tx = txHead().bytes;
    const uint16_t tid = getNextOutgoingTransactionId();
    if (!queue.prepareTx(tx, [tid](const Modbus::Frame& request, ByteBuffer& bytes) {
            return ModbusCodec::TCP::encode(request, bytes, tid);
        })) return 0;

    // The final attachment check commits this send. Binding sendMsg to the
    // connection prevents a second reconnect after the check.
    uint32_t connId = 0;
    int sock = -1;
    const bool sent = _tcpHAL.ensureClientConnected(&connId) && connId &&
                      _isInitialized && queue.commitSend() &&
                      _tcpHAL.sendMsg(tx.data(), tx.size(), -1, &sock, connId) && sock >= 0;
    tx.clear();
    queue.transmitted(sent, xTaskGetTickCount(), _extendedSlaveIds);
    if (queue.waitingForReply()) _currentTransaction.set(sock, connId, tid);
    return 0; // Service one pending event, then recompute the deadline or send again.
}

/* @brief Main task for the RX/TX operations
 * @brief - Waits for the next event in the queues (TCP HAL event or TX request)
 * @brief - Calls handleTxRequest() or processReceivedFrame() accordingly
 * @brief - Suspends on shutdown for deletion by killRxTxTask()
 * @param tcp: The pointer to the TCP interface
 * @note This task is started in begin()
 */
void TCP::rxTxTask(void* tcp) {
    TCP* self = static_cast<TCP*>(tcp);

    while (self->_isInitialized) {
        TickType_t wait = pdMS_TO_TICKS(RXTX_QUEUE_CHECK_TIMEOUT_MS);
        if (!wait) wait = 1;
        if (self->_role == Modbus::CLIENT) {
            wait = self->pollExchange(wait);
        }
        QueueSetMemberHandle_t member = xQueueSelectFromSet(self->_eventQueueSet, wait);

        if (!self->_isInitialized) { break; }

        // On a select() timeout (member == nullptr)
        // we fall through to the transaction-timeout 
        // check (emergency cleanup)
        if (member != nullptr) {
            if (member == self->_txRequestQueue) {
                // ----------- TX path -----------
                void* dummy;
                xQueueReceive(self->_txRequestQueue, &dummy, 0); // clear the signal

                // Check again if still initialized (could be a cleanup signal)
                if (!self->_isInitialized) { break; }

                // Server: send every frame queued (one signal may stand for several responses).
                if (self->_role == Modbus::SERVER) {
                    while (true) {
                        {
                            Lock guard(self->_txMutex);
                            if (self->_txCount == 0) break;
                        }
                        self->handleTxRequest();
                    }
                }
            } else if (member == self->_rxEventQueue) {
                // ----------- RX path -----------
                int sock;
                if (xQueueReceive(self->_rxEventQueue, &sock, 0) == pdTRUE) {
                    uint16_t rcvTid;
                    uint32_t connId;
                    Result fetchRes = self->fetchSocketData(sock, self->_rxBuffer, rcvTid, connId);
                    if (fetchRes == SUCCESS) {
                        ByteBuffer frameView(self->_rxBuffer.data(), self->_rxBuffer.size());
                        self->processReceivedFrame(frameView, sock, connId);
                        self->_rxBuffer.clear(); // reset for next iteration
                    }
                }
            }
        }

        // ----------- Transaction timeout -----------
        // Server: each transaction, unless its response is queued (it ends its transaction itself,
        // sent or not: until then, another request must not take its place)
        if (self->_role == Modbus::SERVER) {
            uint32_t now = TIME_MS();
            Lock guard(self->_txMutex);
            for (auto& txn : self->_serverTxns) {
                if (txn.active && !txn.responseQueued && now - txn.startMs > TCP_TRANSACTION_SAFETY_TIMEOUT_MS) {
                    Modbus::Debug::LOG_MSGF("Transaction timeout on socket %d TID: %d", txn.socketNum, txn.tid);
                    txn.clear();
                }
            }
        }
        if (!self->_isInitialized) { break; }
    }

    Modbus::Debug::LOG_MSGF("ModbusTCP RxTx Task stopping for %s", (self->_role == Modbus::CLIENT ? "CLIENT" : "SERVER"));
    self->_rxTxTaskParked = 1; // Last access to the object
    vTaskSuspend(nullptr);     // Deleted by killRxTxTask()
}

} // namespace ModbusInterface 