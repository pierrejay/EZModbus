#pragma once

#include "core/ModbusWord.hpp"
#include "interfaces/ModbusInterface.hpp"
#include <initializer_list>
#include <type_traits>

#ifndef EZMODBUS_SERVER_MAX_INTERFACES
    #define EZMODBUS_SERVER_MAX_INTERFACES 2
#endif
#ifndef EZMODBUS_SERVER_REQ_MUTEX_TIMEOUT_MS
    #define EZMODBUS_SERVER_REQ_MUTEX_TIMEOUT_MS UINT32_MAX
#endif

namespace Modbus {

// The interfaces, map and all application contexts must outlive the server.
class Server {
public:
    static constexpr size_t MAX_INTERFACES = EZMODBUS_SERVER_MAX_INTERFACES;
    static constexpr uint32_t DEFAULT_REQ_MUTEX_TIMEOUT_MS = EZMODBUS_SERVER_REQ_MUTEX_TIMEOUT_MS;
    using Result = ServerResult;
    static constexpr Result SUCCESS = Result::SUCCESS;
    static constexpr Result ERR_WORD_INVALID = Result::ERR_WORD_INVALID;
    static constexpr Result ERR_WORD_UNSORTED = Result::ERR_WORD_UNSORTED;
    static constexpr Result ERR_WORD_OVERLAP = Result::ERR_WORD_OVERLAP;
    static constexpr Result ERR_WORD_EMPTY = Result::ERR_WORD_EMPTY;
    static constexpr Result ERR_WORD_OVERFLOW = Result::ERR_WORD_OVERFLOW;
    static constexpr Result ERR_WORD_FROZEN = Result::ERR_WORD_FROZEN;
    static constexpr Result ERR_NO_MEMORY = Result::ERR_NO_MEMORY;
    static constexpr Result ERR_BUSY = Result::ERR_BUSY;
    static constexpr Result ERR_INIT_FAILED = Result::ERR_INIT_FAILED;

    static constexpr const char* toString(Result result) {
        switch (result) {
            case SUCCESS: return "success";
            case ERR_WORD_INVALID: return "invalid word";
            case ERR_WORD_UNSORTED: return "unsorted word table";
            case ERR_WORD_OVERLAP: return "overlapping words";
            case ERR_WORD_EMPTY: return "empty word table";
            case ERR_WORD_OVERFLOW: return "word store full";
            case ERR_WORD_FROZEN: return "word store frozen";
            case ERR_NO_MEMORY: return "allocation failed";
            case ERR_BUSY: return "responder or registry busy";
            case ERR_INIT_FAILED: return "invalid interface or initialization failed";
            default: return "unknown result";
        }
    }

private:
    using Interface = ModbusInterface::IInterface;
    struct Binding {
        Server* server;
        Interface* source;
    };
    std::array<Binding, MAX_INTERFACES> bindings{};
    size_t count = 0;
    size_t attached = 0;
    WordTable map{};
    WordStoreBase* builder = nullptr;
    std::atomic<bool> ready{false};
    std::atomic<uint8_t> slaveId{1};
    TickType_t waitTicks = portMAX_DELAY;
    bool rejectUndefined = true;
    Mutex mutex;

    template<size_t N>
    explicit Server(Word (&)[N]) = delete;
    template<size_t N>
    explicit Server(const Word (&words)[N]) : map{words, N} {}
    explicit Server(WordStoreBase& store) : builder(&store) {}

public:
    template<class Map, class Id = int>
    Server(Interface& source, Map& words, Id id = 1, bool strict = true,
           uint32_t timeoutMs = DEFAULT_REQ_MUTEX_TIMEOUT_MS)
        : Server({&source}, words, id, strict, timeoutMs) {}

    template<class Map, class Id = int>
    Server(std::initializer_list<Interface*> sources, Map& words, Id id = 1, bool strict = true,
           uint32_t timeoutMs = DEFAULT_REQ_MUTEX_TIMEOUT_MS)
        : Server(words) {
        static_assert(std::is_integral_v<Id> && !std::is_same_v<Id, bool>,
                      "Pass a numeric unit ID before the strict flag");
        if (id < 0 || id > UINT8_MAX) return;
        slaveId = static_cast<uint8_t>(id);
        rejectUndefined = strict;
        if (timeoutMs != UINT32_MAX) waitTicks = timeoutMs ? timeoutTicks(timeoutMs) : 0;
        if (sources.size() > bindings.size()) return;
        for (auto* source : sources) bindings[count++] = {this, source};
    }

    ~Server() { detach(); }

    // Configure the map and start the server from one application task.
    [[nodiscard]] Result begin();
    uint8_t getSlaveId() const { return slaveId.load(); }
    // Waits for current handlers. Never call from a handler on this server.
    template<class Id>
    [[nodiscard]] bool setSlaveId(Id id) {
        static_assert(std::is_integral_v<Id>, "Pass a numeric unit ID");
        if (std::is_same_v<Id, bool> || static_cast<uint64_t>(id) > UINT8_MAX) return false;
        const auto unit = static_cast<uint8_t>(id);
        if (!acceptsId(unit)) return false;
        Lock guard(mutex);
        slaveId = unit;
        return true;
    }

private:
    bool acceptsId(uint8_t id) const;
    void detach();
    static void receive(const Frame& request, uint32_t id, void* context);
    void handle(Interface& source, const Frame& request, uint32_t id);
};

} // namespace Modbus
