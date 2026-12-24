#include "ModbusServer.h"
#include "core/ModbusCodec.hpp"

namespace Modbus {
namespace detail {

constexpr bool isWrite(FunctionCode fc) {
    return fc == WRITE_REGISTER || fc == WRITE_MULTIPLE_REGISTERS ||
           fc == WRITE_COIL || fc == WRITE_MULTIPLE_COILS;
}

// Coils are packed in a Frame. Handlers see one 0/1 value per bit.
inline ExceptionCode accessBits(const Word& word, const RequestInfo& info,
                                const Frame& request, Frame& response, size_t offset) {
    uint16_t bits[MAX_BIT_WORD_SIZE]{};
    if (isWrite(request.fc)) {
        for (size_t i = 0; i < word.nbRegs; ++i) bits[i] = request.getCoil(offset + i);
        return word.write(word, bits, info);
    }
    const auto result = word.read(word, bits, info);
    if (result != NULL_EXCEPTION) return result;
    for (size_t i = 0; i < word.nbRegs; ++i) {
        const bool bit = bits[i] != 0;
        if (!response.setCoils(&bit, 1, offset + i)) return SLAVE_DEVICE_FAILURE;
    }
    return NULL_EXCEPTION;
}

// The server supplies a validated, frozen table and a separate, zeroed reply.
inline ExceptionCode execute(WordTable table, const Frame& request, Frame& response,
                             bool rejectUndefined, bool broadcast) {
    const auto fc = request.fc;
    if (!isValid(fc)) return ILLEGAL_FUNCTION;
    if (request.exceptionCode != NULL_EXCEPTION) return request.exceptionCode;
    if (!ModbusCodec::isValidRegisterCount(request.regCount, fc, REQUEST)) return ILLEGAL_DATA_VALUE;
    const uint32_t end = uint32_t(request.regAddress) + request.regCount;
    if (end > 65536u) return ILLEGAL_DATA_ADDRESS;

    const auto type = toRegisterType(fc);
    const bool write = isWrite(fc);
    const auto limit = table.data + table.size;
    const auto first = std::lower_bound(table.data, limit, Word{type, request.regAddress, 0, nullptr}, wordBefore);

    // In permissive mode a missing start can still cut through an existing Word.
    if (first != table.data && first[-1].type == type && first[-1].end() > request.regAddress)
        return ILLEGAL_DATA_ADDRESS;

    RequestInfo info{request.regAddress, request.regCount, 0, 0,
                     uint8_t(fc), request.slaveId, false, broadcast};
    uint32_t cursor = request.regAddress;
    for (auto it = first; it != limit && it->type == type && it->startAddr < end; ++it) {
        if (it->end() > end || (write && !it->write)) return ILLEGAL_DATA_ADDRESS;
        if (it->startAddr != cursor) info.gaps = true;
        cursor = it->end();
        ++info.wordCount;
    }
    if (cursor != end) info.gaps = true;
    if (rejectUndefined && info.gaps) return ILLEGAL_DATA_ADDRESS;

    // Every offset is now bounded by the validated protocol quantity. Missing
    // addresses retain their zero value on reads and have no handler on writes.
    for (; info.wordIndex < info.wordCount; ++info.wordIndex) {
        const auto& word = first[info.wordIndex];
        const size_t offset = word.startAddr - request.regAddress;
        ExceptionCode result;
        if (type == COIL || type == DISCRETE_INPUT)
            result = accessBits(word, info, request, response, offset);
        else if (write)
            result = word.write(word, request.data.data() + offset, info);
        else
            result = word.read(word, response.data.data() + offset, info);
        if (result != NULL_EXCEPTION) return result;
    }
    if (fc == WRITE_REGISTER || fc == WRITE_COIL) response.data[0] = request.data[0];
    return NULL_EXCEPTION;
}

inline void dispatch(WordTable table, const Frame& request, Frame& response,
                     bool rejectUndefined = true, bool broadcast = false) {
    response.type = RESPONSE;
    response.fc = request.fc;
    response.slaveId = request.slaveId;
    response.regAddress = request.regAddress;
    response.regCount = request.regCount;
    response.clearData(false);
    response.exceptionCode = execute(table, request, response, rejectUndefined, broadcast);
    // Validate the full handler result before it can narrow to a wire byte.
    if (!isValid(response.exceptionCode)) response.exceptionCode = SLAVE_DEVICE_FAILURE;
    if (response.exceptionCode != NULL_EXCEPTION) response.clearData(false);
}

} // namespace detail

bool Server::acceptsId(uint8_t id) const {
    for (size_t i = 0; i < count; ++i) {
        const auto* source = bindings[i].source;
        if (!source || (!source->checkCatchAllSlaveIds() && !source->checkExtendedSlaveIds() &&
                        id > MAX_SLAVE_ID)) return false;
    }
    return count != 0;
}

bool Server::setSlaveId(uint32_t id) {
    if (id > UINT8_MAX || !acceptsId(id)) return false;
    Lock guard(mutex);
    slaveId = id;
    return true;
}

bool Server::isBusy() {
    if (!ready) return true;
    Lock guard(mutex, 0);
    return !guard.isLocked();
}

// Startup is single-threaded. Don't admit requests until all bindings exist.
Server::Result Server::begin() {
    if (ready) return SUCCESS;
    if (!acceptsId(slaveId)) return ERR_INIT_FAILED;
    for (size_t i = 0; i < count; ++i) {
        const auto* source = bindings[i].source;
        if (source->getRole() != SERVER) return ERR_INIT_FAILED;
        for (size_t j = 0; j < i; ++j)
            if (source == bindings[j].source) return ERR_INIT_FAILED;
    }
    const Result result = builder ? builder->freeze() : map.validate();
    if (result != SUCCESS) return result;
    if (builder) map = builder->table();

    for (size_t i = 0; i < count; ++i) {
        auto& b = bindings[i];
        const auto result = b.source->setResponder(receive, &b);
        if (result != Interface::SUCCESS) {
            detach();
            return result == Interface::ERR_ADD_CALLBACK_BUSY || result == Interface::ERR_BUSY
                ? ERR_BUSY : ERR_INIT_FAILED;
        }
        ++attached;
    }
    // begin() can start receiving immediately, even before it returns.
    for (size_t i = 0; i < count; ++i) {
        if (bindings[i].source->begin() != Interface::SUCCESS) {
            detach();
            return ERR_INIT_FAILED;
        }
    }
    ready = true;
    return SUCCESS;
}

void Server::detach() {
    ready = false;
    for (size_t i = 0; i < attached; ++i)
        configASSERT(!bindings[i].source->onInterfaceTask());
    while (attached) {
        auto& b = bindings[--attached];
        b.source->removeRcvCallbacks(&b);
    }
}

void Server::receive(const Frame& request, uint32_t id, void* context) {
    auto& b = *static_cast<Binding*>(context);
    if (request.type != REQUEST) return;
    b.server->handle(*b.source, request, id);
}

void Server::handle(Interface& source, const Frame& request, uint32_t id) {
    const bool addressed = !source.checkCatchAllSlaveIds();
    const bool broadcast = addressed && isBroadcastId(request.slaveId);
    if (broadcast && !detail::isWrite(request.fc)) return;
    const auto matches = [&] {
        const auto current = slaveId.load();
        return !addressed || broadcast || !current || request.slaveId == current;
    };
    if (!matches()) return;

    Frame reply;
    {
        Lock guard(mutex, waitTicks);
        // The Unit ID or TCP transaction can change while waiting.
        if (!matches() || !source.isExchangeOpen(id)) return;
        // Do not run handlers until every interface has started. A silent
        // return here would strand the TCP transaction until its timeout.
        if (!ready || !guard.isLocked()) {
            if (broadcast) return;
            makeException(request, reply, SLAVE_DEVICE_BUSY);
        } else {
            detail::dispatch(map, request, reply, rejectUndefined, broadcast);
        }
    }
    // A simultaneous request may already be filling its own reply here.
    if (!broadcast && source.sendFrame(reply, id) != Interface::SUCCESS)
        Debug::LOG_MSG("Failed to queue server response");
}

} // namespace Modbus
