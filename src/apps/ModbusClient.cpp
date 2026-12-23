#include "ModbusClient.h"

namespace Modbus {

Client::Client(ModbusInterface::IInterface& interface, uint32_t timeoutMs)
    : _interface(interface), _waitTicks(timeoutTicks(timeoutMs)) {}

// External calls must have returned. A callback already committed by the
// interface is joined before its context or the semaphore can disappear.
Client::~Client() {
    if (_isInitialized) _interface.close(&_slot);
}

Client::Result Client::begin() {
    if (_isInitialized) return SUCCESS;
    if (_interface.getRole() != CLIENT || _interface.begin() != ModbusInterface::IInterface::SUCCESS)
        return Error(ERR_INIT_FAILED);
    _isInitialized = true;
    return SUCCESS;
}

// Helpers report a refused operation even when the caller omits detail.
// Raw sendRequest preserves transport success and the full exception frame.
Client::Result Client::transfer(Frame& frame, ExceptionCode* detail) {
    const auto result = sendRequest(frame, frame);
    if (result != SUCCESS) return Error(result);
    if (frame.exceptionCode == NULL_EXCEPTION) return SUCCESS;
    if (detail) *detail = frame.exceptionCode;
    return ERR_EXCEPTION;
}

bool Client::isReady() {
    return _isInitialized && _interface.available(_slot);
}

Client::Result Client::sendRequest(const Frame& request, Frame& response) {
    if (!_isInitialized) return ERR_NOT_INITIALIZED;
    if (_interface.onInterfaceTask()) return ERR_BUSY;
    const auto start = xTaskGetTickCount();
    const auto result = _interface.submit(_slot, request);
    if (result != SUCCESS) return result;
    const TickType_t elapsed = xTaskGetTickCount() - start;
    return _interface.wait(_slot, elapsed < _waitTicks ? _waitTicks - elapsed : 0, response);
}

Client::Result Client::sendRequest(const Frame& request, ResponseCallback cb, void* userCtx) {
    if (!_isInitialized) return ERR_NOT_INITIALIZED;
    if (!cb) return ERR_INVALID_FRAME;
    return _interface.submit(_slot, request, cb, userCtx);
}

} // namespace Modbus
