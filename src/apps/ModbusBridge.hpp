#pragma once

#include "interfaces/ModbusInterface.hpp"

#ifndef EZMODBUS_BRIDGE_QUEUE_SIZE
    #define EZMODBUS_BRIDGE_QUEUE_SIZE 4
#endif

namespace Modbus {

class Bridge {
    using Interface = ModbusInterface::IInterface;
public:
    enum Result { SUCCESS, ERR_INIT_FAILED };
    static constexpr const char* toString(Result result) {
        return result == SUCCESS ? "success" : "init failed";
    }

    static constexpr size_t QUEUE_SIZE = EZMODBUS_BRIDGE_QUEUE_SIZE;
    static_assert(QUEUE_SIZE > 0, "EZMODBUS_BRIDGE_QUEUE_SIZE must be at least 1");

    // Interfaces outlive the bridge. Either argument may be the initiator.
    Bridge(Interface& a, Interface& b)
        : server(a.getRole() == SERVER ? a : b), master(a.getRole() == MASTER ? a : b) {
        for (auto& slot : slots) {
            slot.server = &server;
            slot.owner = this; // One turn for the whole Bridge
        }
    }

    [[nodiscard]] Result begin() {
        if (ready) return SUCCESS;
        if (server.getRole() != SERVER || master.getRole() != MASTER) return ERR_INIT_FAILED;

        // Reserve the responder before starting either interface. An interface
        // may already be shared and receiving requests while begin() runs.
        const auto result = server.setResponder([](const Frame& request, uint32_t id, void* ctx) {
            static_cast<Bridge*>(ctx)->receive(request, id);
        }, this);
        if (result != Interface::SUCCESS) return ERR_INIT_FAILED;
        if (master.begin() != Interface::SUCCESS || server.begin() != Interface::SUCCESS) {
            server.removeRcvCallbacks(this);
            return ERR_INIT_FAILED;
        }
        ready = true;
        return SUCCESS;
    }

    ~Bridge() {
        if (!ready) return;
        configASSERT(!master.onInterfaceTask() && !server.onInterfaceTask());
        server.removeRcvCallbacks(this); // Join the producer before detaching its slots.
        master.close(slots, Capacity);
    }

private:
    struct Relay : Exchange {
        Interface* server;
    };
    static constexpr size_t Capacity = QUEUE_SIZE + 1;
    static_assert(Capacity < ExchangeQueue::Capacity,
                  "EZMODBUS_BRIDGE_QUEUE_SIZE must leave room for a local Client in the interface queue");
    Interface& server;
    Interface& master;
    Relay slots[Capacity];
    std::atomic<bool> ready{false};

    static bool broadcast(const Interface& port, uint8_t id) {
        return !port.checkExtendedSlaveIds() && isBroadcastId(id);
    }

    void receive(const Frame& request, uint32_t id) {
        if (request.type != REQUEST) return;
        // Never translate an addressed TCP write into a serial broadcast, or
        // a serial broadcast into an addressed TCP operation.
        const bool silent = broadcast(server, request.slaveId);
        if (silent && master.checkExtendedSlaveIds()) return;
        if (!silent && broadcast(master, request.slaveId)) {
            reject(server, request, {nullptr, id}, GATEWAY_PATH_UNAVAILABLE);
            return;
        }
        if (!ready) {
            reject(server, request, {nullptr, id}, SLAVE_DEVICE_BUSY);
            return;
        }
        const auto token = silent ? RequestToken{} : server.watchExchange(id);
        if (!token.valid()) return;
        if (request.exceptionCode != NULL_EXCEPTION) {
            reject(server, request, token, request.exceptionCode);
            return;
        }
        for (auto& slot : slots) {
            const auto result = master.submit(slot, request, completed, &slot, token);
            if (result == Exchange::SUCCESS) return;
            if (result != Exchange::ERR_BUSY) {
                reject(server, request, token, GATEWAY_PATH_UNAVAILABLE);
                return;
            }
        }
        reject(server, request, token, SLAVE_DEVICE_BUSY);
    }

    static void completed(Exchange::Result result, const Frame* reply, void* ctx) {
        auto& slot = *static_cast<Relay*>(ctx);
        if (!slot.upstream.valid() || broadcast(*slot.server, slot.frame.slaveId)) return;
        if (reply) {
            if (slot.server->sendFrame(*reply, slot.upstream.id) != Interface::SUCCESS)
                Debug::LOG_MSG("Failed to queue Bridge response");
        } else if (result != Exchange::CANCELLED) {
            const bool pathError = result == Exchange::ERR_TX_FAILED || result == Exchange::ERR_INVALID_FRAME;
            reject(*slot.server, slot.frame, slot.upstream,
                   pathError ? GATEWAY_PATH_UNAVAILABLE : GATEWAY_TARGET_DEVICE_FAILED_TO_RESPOND);
        }
    }

    static void reject(Interface& server, const Frame& request,
                       RequestToken token, ExceptionCode code) {
        if (broadcast(server, request.slaveId) || !token.valid()) return;
        Frame error;
        error.type = RESPONSE;
        error.slaveId = request.slaveId;
        error.fc = request.fc;
        error.exceptionCode = code;
        if (server.sendFrame(error, token.id) != Interface::SUCCESS)
            Debug::LOG_MSG("Failed to queue Bridge exception");
    }
};

} // namespace Modbus
