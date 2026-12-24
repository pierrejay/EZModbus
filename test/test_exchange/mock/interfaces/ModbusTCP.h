#pragma once

namespace ModbusInterface { struct TCP; }

namespace ModbusHAL {
// Fake only connection setup and socket I/O. Decode every outbound TCP ADU.
struct TCP {
    ModbusInterface::TCP* task = nullptr;
    int socket = 7;
    uint32_t connection = 41;
    bool connected = true;
    std::function<void()> connecting, sending, watching;
    static constexpr size_t MAX_ACTIVE_SOCKETS = 6; // Allow a full five-relay Bridge plus one waiting peer.
    ConnectionRequests<MAX_ACTIVE_SOCKETS> watches;
    Modbus::RequestStatus* watchRequest(int, uint32_t conn, uint32_t id) {
        auto* status = watches.bind(conn, id);
        if (watching) watching();
        return status;
    }
    struct Sent { Modbus::Frame frame; uint16_t tid; uint32_t connection; };
    std::vector<Sent> sent;
    bool isConnectionAlive(int sock, uint32_t id) const {
        return connected && sock == socket && id == connection;
    }
    bool ensureClientConnected(uint32_t* id) {
        if (connecting) connecting();
        *id = connection;
        return connected;
    }
    bool sendMsg(const uint8_t* bytes, size_t size, int, int* sock, uint32_t bound) {
        if (sending) sending();
        if (!bound || connection != bound) return false;
        ByteBuffer view(bytes, size);
        Modbus::Frame frame;
        if (ModbusCodec::TCP::decode(view, frame, Modbus::REQUEST) != ModbusCodec::SUCCESS) std::abort();
        *sock = socket;
        sent.push_back({frame, uint16_t(bytes[0] << 8 | bytes[1]), bound});
        return true;
    }
};
}

namespace ModbusInterface {
struct TCP : IInterface {
    TCP(ModbusHAL::TCP& hal, Modbus::Role role, uint32_t ms = EZMODBUS_RESPONSE_TIMEOUT_MS)
        : IInterface(ms), _tcpHAL(hal) { _role = role; _extendedSlaveIds = true; _catchAllSlaveIds = role == Modbus::SERVER; }
    bool isReady() override { return _isInitialized; }
    ModbusHAL::TCP& _tcpHAL;
    bool _isInitialized = false;
    std::atomic<bool> wake{false};
    uint16_t _lastOutgoingTid = 0;
    struct {
        bool active = false;
        int socketNum;
        uint32_t connId;
        uint16_t tid;
        void clear() { active = false; }
        void set(int sock, uint32_t conn, uint16_t id) {
            active = true;
            socketNum = sock;
            connId = conn;
            tid = id;
        }
    } _currentTransaction;
    struct TxSlot {
        uint8_t data[ModbusCodec::TCP::MAX_FRAME_SIZE];
        ByteBuffer bytes{data, sizeof(data)};
    } tx;
    TxSlot& txHead() { return tx; }
    void wakeExchange() override { wake = true; }
    uint16_t getNextOutgoingTransactionId();
    TickType_t pollExchange(TickType_t maxSleep);
    bool matchesTransaction(int sock, uint32_t conn, uint16_t tid) const;
    TickType_t run() {
        auto previous = currentTask;
        currentTask = this;
        wake = false;
        auto ticks = pollExchange(100);
        currentTask = previous;
        return ticks;
    }
    void reply(Modbus::Frame frame, uint16_t tid, uint32_t conn, int sock = 7) {
        if (!matchesTransaction(sock, conn, tid)) return;
        auto previous = currentTask;
        currentTask = this;
        _exchanges.receive(frame, testTicks);
        currentTask = previous;
    }

    // Server side records every attempted reply, including misrouted ones.
    static constexpr size_t TX_SLOTS = ModbusHAL::TCP::MAX_ACTIVE_SOCKETS;
    TaskHandle_t _rxTxTaskHandle = this;
    Mutex _txMutex;
    // Only the transaction being dispatched can be watched by an RX callback.
    struct TransactionCtx {
        int socketNum;
        uint32_t connId, exchangeId;
        bool responseQueued = false;
        Modbus::RequestStatus* watched = nullptr;
        void revoke() {
            if (watched) watched->revoke(exchangeId);
            watched = nullptr;
        }
    } incoming{};
    TransactionCtx* findServerTransaction(uint32_t id) {
        return incoming.exchangeId == id ? &incoming : nullptr;
    }
    struct Reply { Modbus::Frame frame; uint32_t id; };
    std::vector<Reply> replies;
    std::function<void()> beforeSend;

    TaskHandle_t getRxTxTaskHandle() override { return this; }
    Result begin() override {
        _tcpHAL.task = this;
        _isInitialized = true;
        return SUCCESS;
    }
    void receive(const Modbus::Frame& frame, uint32_t id, uint32_t conn) {
        auto previous = currentTask;
        currentTask = this;
        incoming = {_tcpHAL.socket, conn, id};
        notifyCallbacks(frame, id);
        currentTask = previous;
    }
    Modbus::RequestToken watchExchange(uint32_t id) override;
    Result sendFrame(const Modbus::Frame& frame, uint32_t id) override {
        if (beforeSend) beforeSend();
        replies.push_back({frame, id});
        return SUCCESS;
    }
};
}

#include "interfaces/ModbusTCPExchange.hpp"
