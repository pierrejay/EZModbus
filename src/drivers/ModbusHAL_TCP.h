/**
 * @file ModbusHAL_TCP.h
 * @brief Event-driven HAL wrapper for TCP sockets using ESP socket API (header)
 */

#pragma once

#include "core/ModbusCore.h"
#include "utils/ModbusDebug.hpp"

#include <sys/socket.h>
#include <netdb.h>
#include <errno.h>
#include <fcntl.h>
#include <string.h>
#include <arpa/inet.h>
#include "esp_netif.h"

#ifndef EZMODBUS_HAL_TCP_MAX_ACTIVE_SOCKETS // TCP max active sockets (#)
    #define EZMODBUS_HAL_TCP_MAX_ACTIVE_SOCKETS 4
#endif
#ifndef EZMODBUS_HAL_TCP_RX_Q_SIZE // TCP RX queue size (# of frames to be signaled)
    #define EZMODBUS_HAL_TCP_RX_Q_SIZE 16
#endif
#ifndef EZMODBUS_HAL_TCP_TASK_STACK_SIZE // TCP RX/TX task stack size (bytes)
    #define EZMODBUS_HAL_TCP_TASK_STACK_SIZE 4096
#endif
#ifndef EZMODBUS_HAL_TCP_KEEPALIVE_IDLE_S // TCP keepalive: idle time before the first probe (s), 0 disables keepalive
    #define EZMODBUS_HAL_TCP_KEEPALIVE_IDLE_S 10
#endif
#ifndef EZMODBUS_HAL_TCP_KEEPALIVE_INTVL_S // TCP keepalive: interval between probes (s)
    #define EZMODBUS_HAL_TCP_KEEPALIVE_INTVL_S 5
#endif
#ifndef EZMODBUS_HAL_TCP_KEEPALIVE_CNT // TCP keepalive: unanswered probes before the connection is closed (#)
    #define EZMODBUS_HAL_TCP_KEEPALIVE_CNT 3
#endif
#ifndef EZMODBUS_HAL_TCP_EVICT_IDLE_S // TCP server, all sockets taken: a new connection replaces the one idle the longest, if idle for at least this time (s), 0 refuses it
    #define EZMODBUS_HAL_TCP_EVICT_IDLE_S 30
#endif


namespace ModbusHAL {

// Stable addresses even when the HAL compacts its socket array. The socket
// lock serializes bind and disconnect. The server may revoke a single request
// under its own lock, without calling the bridge or taking the socket lock.
template<std::size_t N>
class ConnectionRequests {
public:
    Modbus::RequestStatus* bind(uint32_t connection, uint32_t request) {
        if (!connection || !request) return nullptr;
        for (auto& entry : entries) {
            if (!entry.status.id.load()) {
                entry.connection = connection;
                entry.status.id.store(request);
                return &entry.status;
            }
        }
        return nullptr;
    }

    void disconnect(uint32_t connection) {
        for (auto& entry : entries) {
            if (entry.connection == connection) entry.status.id.store(0);
        }
    }

private:
    struct Entry {
        uint32_t connection = 0;
        Modbus::RequestStatus status;
    };
    Entry entries[N];
};

class TCP {
public:
    enum CfgMode { UNINIT, SERVER, CLIENT };

    static constexpr size_t MAX_ACTIVE_SOCKETS = (size_t)EZMODBUS_HAL_TCP_MAX_ACTIVE_SOCKETS;
    static constexpr size_t RX_QUEUE_SIZE = (size_t)EZMODBUS_HAL_TCP_RX_Q_SIZE; // Number of Modbus frames the RX queue can hold
    static constexpr size_t TCP_TASK_STACK_SIZE = (size_t)EZMODBUS_HAL_TCP_TASK_STACK_SIZE;
    static constexpr size_t MAX_MODBUS_FRAME_SIZE = 260;  // Modbus TCP max frame size (MBAP + PDU)
    static constexpr uint32_t SELECT_TIMEOUT_MS = 1000; // select() timeout in milliseconds (1s = low CPU usage)
    static constexpr uint32_t CONNECT_TIMEOUT_SEC = 5;  // Connect timeout in seconds (5s)
    static constexpr uint32_t SEND_BUDGET_MS = 50;      // Bounded retry budget to flush a short write (TX buffer full)
    // Keepalive: a dead peer is detected after IDLE + INTVL * CNT seconds without traffic (25 s by default)
    static constexpr int KEEPALIVE_IDLE_S = EZMODBUS_HAL_TCP_KEEPALIVE_IDLE_S;
    static constexpr int KEEPALIVE_INTVL_S = EZMODBUS_HAL_TCP_KEEPALIVE_INTVL_S;
    static constexpr int KEEPALIVE_CNT = EZMODBUS_HAL_TCP_KEEPALIVE_CNT;
    // Server with all its sockets taken: a new connection replaces the one that hasn't sent anything
    // for the longest time, if for EVICT_IDLE_MS at least (a client that leaks connections can't lock
    // the server out). Above the longest response time, a connection with a request in progress isn't idle
    static constexpr uint32_t EVICT_IDLE_MS = (uint32_t)EZMODBUS_HAL_TCP_EVICT_IDLE_S * 1000;

    // Recovery configuration constants
    static constexpr int MAX_SELECT_ERRORS = 5;               // Max select() errors before long sleep
    static constexpr uint32_t SELECT_RECOVERY_SLEEP_MS = 2000; // Sleep after MAX_SELECT_ERRORS (2s)
    static constexpr uint32_t SELECT_BACKOFF_BASE_MS = 1000;   // Progressive backoff base (1s)
    static constexpr int MAX_EMPTY_HITS = 3;                   // Max empty rounds before anti-spin pause
    static constexpr uint32_t ANTI_SPIN_DELAY_MS = 10;        // Anti-spin EAGAIN delay (10ms)

    TCP();
    explicit TCP(uint16_t serverPort);                       // Server
    TCP(const char* serverIP, uint16_t port);                // Client
    ~TCP();

    // Disable copy and assign
    TCP(const TCP&) = delete;
    TCP& operator=(const TCP&) = delete;

    // Setup methods
    [[nodiscard]] bool begin();
    [[nodiscard]] bool beginServer(uint16_t port, uint32_t ip = INADDR_ANY);
    [[nodiscard]] bool beginClient(const char* serverIP, uint16_t port);
    void stop();

    // Main API
    // Connection IDs (non-zero) tell apart two successive connections reusing the same socket number:
    // pass the ID of the connection an operation is meant for, 0 to skip the check
    // (client mode: a send bound to a connection fails instead of reconnecting)
    [[nodiscard]] bool sendMsg(const uint8_t* payload, const size_t len, const int destSocket = -1, int* actualSocket = nullptr,
                 uint32_t connId = 0, uint32_t* actualConnId = nullptr);
    [[nodiscard]] size_t readSocketData(int socketNum, uint8_t* dst, size_t maxLen, uint32_t connId = 0, uint32_t* actualConnId = nullptr);
    void closeConnection(int socketNum, uint32_t connId);
    [[nodiscard]] bool ensureClientConnected(uint32_t* connId = nullptr);

    // Monitoring
    size_t getActiveSocketCount();
    bool isServerRunning() const;
    bool isClientConnected();
    bool isConnectionAlive(int socketNum, uint32_t connId);
    // Server only. Bind while dispatching a request on the TCP task.
    Modbus::RequestStatus* watchRequest(int socketNum, uint32_t connId, uint32_t exchangeId);

    // Get HAL configuration mode (server/client/uninit)
    CfgMode getMode() const { return _cfgMode; }

    // Give access to RX queue for QueueSet integration (read only)
    QueueHandle_t getRxQueueHandle() const { return _rxQueue; }
    // Add / remove the RX queue to / from the consumer's QueueSet (see attachRxQueue())
    bool attachRxQueue(QueueSetHandle_t set);
    bool detachRxQueue(QueueSetHandle_t set);

private:
    StaticQueue_t _rxQueueBuf;
    uint8_t _rxQueueStorage[RX_QUEUE_SIZE * sizeof(int)];

    // Task for handling socket events and data
    static void tcpTask(void* param);
    StaticTask_t _tcpTaskBuf;
    StackType_t _tcpTaskStack[TCP_TASK_STACK_SIZE];
    void runTcpTask(); // Internal method called by the FreeRTOS task

    // Socket management
    bool setupServerSocket(uint16_t port, uint32_t ip);
    bool setupClientSocket(const char* serverIP, uint16_t port);
    void closeSocket(int sock);
    void cleanupDeadSockets();  // Clean up dead sockets (EBADF recovery)
    bool evictIdlestLocked();   // Caller holds _socketsMutex: true if a socket was closed to make room

    // Internal state
    TaskHandle_t _tcpTaskHandle;
    std::atomic<uint32_t> _tcpTaskParked{0}; // Set by the task once it no longer uses this object (see stop())
    QueueHandle_t _rxQueue;
    // Fixed-size storage for active sockets (used in server mode)
    ConnectionRequests<MAX_ACTIVE_SOCKETS> _requests;
    int _activeSockets[MAX_ACTIVE_SOCKETS] = {0};
    uint32_t _activeConnIds[MAX_ACTIVE_SOCKETS] = {0}; // Connection ID of each active socket
    uint32_t _activeLastRxMs[MAX_ACTIVE_SOCKETS] = {0}; // Last time each active socket received data
    uint32_t _clientConnId = 0;                         // Connection ID of the client socket
    uint32_t _lastConnId = 0;
    uint32_t newConnectionIdLocked();                   // Caller holds _socketsMutex
    uint32_t connectionIdLocked(int sock) const;        // Caller holds _socketsMutex, 0 if not tracked
    size_t _activeSocketCount = 0; // Current number of active sockets
    int _listenSocket;              // Server listen socket
    int _clientSocket;              // Client mode connected socket
    bool _isServer;                 // True if running in server mode
    std::atomic<uint32_t> _isRunning{0}; // Task control flag (read by the task)
    
    // Mutex for protecting shared resources like _activeSockets
    Mutex _socketsMutex; 

    // Config stored if constructor parameters are provided
    CfgMode _cfgMode = CfgMode::UNINIT;
    char _cfgIP[16] = {0}; // Enough to hold standard dotted IPv4 string
    uint16_t _cfgPort = 0;
    uint32_t _bindIP = INADDR_ANY;
};

} // namespace ModbusHAL
