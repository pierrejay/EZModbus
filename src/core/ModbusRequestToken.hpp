#pragma once

#include <atomic>
#include <cstdint>
#include <cstddef>

namespace Modbus {

// Only the matching transaction may end a watch. A disconnected socket's
// entry can be reused before the TCP task clears its old transaction.
struct RequestStatus {
    std::atomic<uint32_t> id{0};
    void revoke(uint32_t expected) { id.compare_exchange_strong(expected, 0); }
};

// A queued operation may depend on an upstream request. Its source owns
// the atomic word and must outlive the queue entry. Local work has no source.
struct RequestToken {
    const RequestStatus* source = nullptr;
    uint32_t id = 0;

    bool valid() const { return !source || (id != 0 && source->id.load() == id); }
};

} // namespace Modbus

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

} // namespace ModbusHAL
