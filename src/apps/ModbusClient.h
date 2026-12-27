/**
 * @file ModbusClient.h
 * @brief Modbus client class header
 */

#pragma once

#include "core/ModbusCore.h"
#include "interfaces/ModbusInterface.hpp"
#include "utils/ModbusDebug.hpp"
#include <type_traits>

#ifndef EZMODBUS_CLIENT_REQ_TIMEOUT // Client request timeout (ms)
    #define EZMODBUS_CLIENT_REQ_TIMEOUT 1500
#endif

namespace Modbus {

class Client {
public:
    // ===================================================================================
    // CONSTANTS
    // ===================================================================================

    static constexpr uint32_t DEFAULT_REQUEST_TIMEOUT_MS = (uint32_t)EZMODBUS_CLIENT_REQ_TIMEOUT; // Blocking wait, including queue time
    using Result = Exchange::Result;
    static constexpr Result SUCCESS = Exchange::SUCCESS;
    static constexpr Result ERR_EXCEPTION = Exchange::ERR_EXCEPTION;
    static constexpr Result PENDING = Exchange::PENDING;
    static constexpr Result ERR_INVALID_FRAME = Exchange::ERR_INVALID_FRAME;
    static constexpr Result ERR_BUSY = Exchange::ERR_BUSY;
    static constexpr Result ERR_TX_FAILED = Exchange::ERR_TX_FAILED;
    static constexpr Result ERR_TIMEOUT = Exchange::ERR_TIMEOUT;
    static constexpr Result ERR_CONNECTION_LOST = Exchange::ERR_CONNECTION_LOST;
    static constexpr Result ERR_WAIT_TIMEOUT = Exchange::ERR_WAIT_TIMEOUT;
    static constexpr Result ERR_INVALID_RESPONSE = Exchange::ERR_INVALID_RESPONSE;
    static constexpr Result ERR_NOT_INITIALIZED = Exchange::ERR_NOT_INITIALIZED;
    static constexpr Result ERR_INIT_FAILED = Exchange::ERR_INIT_FAILED;

    static constexpr const char* toString(const Result result) {
        switch (result) {
            case SUCCESS: return "success";
            case ERR_EXCEPTION: return "Modbus exception";
            case PENDING: return "no data (ongoing transaction)";
            case ERR_INVALID_FRAME: return "invalid frame";
            case ERR_BUSY: return "busy";
            case ERR_TX_FAILED: return "tx failed";
            case ERR_TIMEOUT: return "response timeout";
            case ERR_INVALID_RESPONSE: return "invalid response";
            case ERR_NOT_INITIALIZED: return "client not initialized";
            case ERR_INIT_FAILED: return "init failed";
            case ERR_CONNECTION_LOST: return "connection lost after TX";
            case ERR_WAIT_TIMEOUT: return "client wait timeout";
            case Exchange::CANCELLED: return "cancelled";
            default: return "unknown result";
        }
    }

     // Helper to cast an error
    // - Returns a Result
    // - Captures point of call context & prints a log message when debug 
    // is enabled. No overhead when debug is disabled (except for
    // the desc string, if any)
    static inline Result Error(Result res, const char* desc = nullptr
                        #ifdef EZMODBUS_DEBUG
                        , Modbus::Debug::CallCtx ctx = Modbus::Debug::CallCtx()
                        #endif
                        ) {
        #ifdef EZMODBUS_DEBUG
            if (desc && *desc != '\0') {
                Modbus::Debug::LOG_MSGF_CTX(ctx, "Error: %s (%s)", toString(res), desc);
            } else {
                Modbus::Debug::LOG_MSGF_CTX(ctx, "Error: %s", toString(res));
            }
        #endif
        return res;
    }

    // Helper to cast a success
    // - Returns Result::SUCCESS
    // - Captures point of call context & prints a log message when debug 
    // is enabled. No overhead when debug is disabled (except for
    // the desc string, if any)
    static inline Result Success(const char* desc = nullptr
                          #ifdef EZMODBUS_DEBUG
                          , Modbus::Debug::CallCtx ctx = Modbus::Debug::CallCtx()
                          #endif
                          ) {
        #ifdef EZMODBUS_DEBUG
            if (desc && *desc != '\0') {
                Modbus::Debug::LOG_MSGF_CTX(ctx, "Success: %s", desc);
            }
        #endif
        return SUCCESS;
    }

    // ===================================================================================
    // TYPE ALIAS FOR ASYNCHRONOUS CALLBACKS
    // ===================================================================================

    using ResponseCallback = Exchange::ResponseCallback;

    Client(ModbusInterface::IInterface& interface, uint32_t timeoutMs = DEFAULT_REQUEST_TIMEOUT_MS);
    ~Client();

    [[nodiscard]] Result begin();
    // A wait timeout detaches the caller. A committed write may still execute.
    [[nodiscard]] Result sendRequest(const Frame& request, Frame& response);
    // SUCCESS means accepted. The callback runs on the interface task, possibly
    // before return. Copy the borrowed reply before leaving the callback.
    [[nodiscard]] Result sendRequest(const Frame& request, ResponseCallback cb, void* userCtx = nullptr);

    // ===================================================================================
    // CONVENIENCE HELPER METHODS
    // ===================================================================================

    // Supply qty elements. Registers require uint16_t. Bits accept bool or uint16_t.
    template<typename T, typename Id>
    [[nodiscard]] Result read(Id slaveId, Modbus::RegisterType regType, uint64_t startAddr,
                uint64_t qty, T* dst, Modbus::ExceptionCode* rspExcep = nullptr);

    // Coils accept bool or uint16_t (nonzero means on). Holding registers require uint16_t.
    template<typename T, typename Id>
    [[nodiscard]] Result write(Id slaveId, Modbus::RegisterType regType, uint64_t startAddr,
                 uint64_t qty, const T* src, Modbus::ExceptionCode* rspExcep = nullptr);


private:
    Result transfer(Frame& frame, ExceptionCode* detail);
    ModbusInterface::IInterface& _interface;
    const TickType_t _waitTicks;
    bool _isInitialized = false;
    BinarySemaphore _completed;
    Exchange _slot{_completed};
};

// ===================================================================================
// TEMPLATE IMPLEMENTATIONS FOR READ/WRITE HELPERS
// ===================================================================================

template<typename T, typename Id>
Client::Result Client::read(Id slaveId, Modbus::RegisterType regType, uint64_t startAddr,
                            uint64_t qty, T* dst, Modbus::ExceptionCode* rspExcep) {
    static_assert(std::is_same_v<T, uint16_t> || std::is_same_v<T, bool>,
                  "Client::read requires a uint16_t or bool buffer");
    static_assert(std::is_integral_v<Id> && !std::is_same_v<Id, bool>, "Pass a numeric unit ID");
    if (rspExcep) *rspExcep = NULL_EXCEPTION;
    if (static_cast<uint64_t>(slaveId) > UINT8_MAX) return Error(ERR_INVALID_FRAME, "invalid unit ID");
    if (startAddr > MAX_REG_ADDR || qty > UINT16_MAX) return Error(ERR_INVALID_FRAME);
    if (!dst || !qty) return Error(ERR_INVALID_FRAME, "invalid buffer or quantity");
    const bool bits = regType == COIL || regType == DISCRETE_INPUT;
    if (!bits && std::is_same_v<T, bool>) return Error(ERR_INVALID_FRAME, "registers require uint16_t");

    Frame frame;
    frame.type = Modbus::REQUEST;
    frame.slaveId = static_cast<uint8_t>(slaveId);
    frame.regAddress = static_cast<uint16_t>(startAddr);
    frame.regCount = static_cast<uint16_t>(qty);

    // Set function code based on register type
    switch (regType) {
        case Modbus::COIL:
            frame.fc = Modbus::READ_COILS;
            break;
        case Modbus::DISCRETE_INPUT:
            frame.fc = Modbus::READ_DISCRETE_INPUTS;
            break;
        case Modbus::HOLDING_REGISTER:
            frame.fc = Modbus::READ_HOLDING_REGISTERS;
            break;
        case Modbus::INPUT_REGISTER:
            frame.fc = Modbus::READ_INPUT_REGISTERS;
            break;
        default:
            return Error(ERR_INVALID_FRAME, "invalid register type");
    }

    const auto result = transfer(frame, rspExcep);
    if (result != SUCCESS) return result;

    if (bits) {
        for (uint16_t i = 0; i < qty; ++i) dst[i] = frame.getCoil(i);
    } else if constexpr (std::is_same_v<T, uint16_t>) {
        if (frame.getRegisters(dst, qty) != qty) return Error(ERR_INVALID_RESPONSE);
    }
    return SUCCESS;
}

template<typename T, typename Id>
Client::Result Client::write(Id slaveId, Modbus::RegisterType regType, uint64_t startAddr,
                             uint64_t qty, const T* src, Modbus::ExceptionCode* rspExcep) {
    static_assert(std::is_same_v<T, uint16_t> || std::is_same_v<T, bool>,
                  "Client::write requires a uint16_t or bool buffer");
    static_assert(std::is_integral_v<Id> && !std::is_same_v<Id, bool>, "Pass a numeric unit ID");
    if (rspExcep) *rspExcep = NULL_EXCEPTION;
    if (static_cast<uint64_t>(slaveId) > UINT8_MAX) return Error(ERR_INVALID_FRAME, "invalid unit ID");
    if (startAddr > MAX_REG_ADDR || qty > UINT16_MAX) return Error(ERR_INVALID_FRAME);
    if (!src || !qty) return Error(ERR_INVALID_FRAME, "invalid buffer or quantity");

    Frame frame;
    frame.type = REQUEST;
    frame.slaveId = static_cast<uint8_t>(slaveId);
    frame.regAddress = static_cast<uint16_t>(startAddr);
    if (regType == COIL) {
        frame.fc = qty == 1 ? WRITE_COIL : WRITE_MULTIPLE_COILS;
        if (qty > MAX_COILS_WRITE || !frame.setCoils(src, qty)) return Error(ERR_INVALID_FRAME);
    } else if (regType == HOLDING_REGISTER) {
        if constexpr (std::is_same_v<T, uint16_t>) {
            frame.fc = qty == 1 ? WRITE_REGISTER : WRITE_MULTIPLE_REGISTERS;
            if (qty > MAX_REGISTERS_WRITE || !frame.setRegisters(src, qty)) return Error(ERR_INVALID_FRAME);
        } else {
            return Error(ERR_INVALID_FRAME, "registers require uint16_t");
        }
    } else {
        return Error(ERR_INVALID_FRAME, "register type not writable");
    }
    return transfer(frame, rspExcep);
}

} // namespace Modbus
