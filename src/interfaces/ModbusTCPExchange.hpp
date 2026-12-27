#pragma once

namespace ModbusInterface {

// The counter belongs to the connection owner, never to an Exchange.
// Called exclusively by the interface task.
inline uint16_t TCP::getNextOutgoingTransactionId() {
    if (_lastOutgoingTid == 0xFFFF) _lastOutgoingTid = 0;
    return ++_lastOutgoingTid;
}

inline bool TCP::matchesTransaction(int sock, uint32_t connId, uint16_t tid) const {
    return _currentTransaction.active && _currentTransaction.socketNum == sock &&
           _currentTransaction.connId == connId && _currentTransaction.tid == tid;
}

// Only the interface task runs this path. Use the existing TX storage and
// transaction identity. Never borrow the requester's frame during socket I/O.
inline TickType_t TCP::pollExchange(TickType_t maxSleep) {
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

inline Modbus::RequestToken TCP::watchExchange(uint32_t id) {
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

} // namespace ModbusInterface
