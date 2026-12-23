/**
 * @file ModbusClient.h
 * @brief Modbus client class header
 */

#pragma once

#include "core/ModbusCore.h"
#include "interfaces/ModbusInterface.hpp"
#include "utils/ModbusDebug.hpp"
#include <cmath>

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

    Result begin();
    // A wait timeout detaches the caller. A committed write may still execute.
    Result sendRequest(const Frame& request, Frame& response);
    // SUCCESS means accepted. The callback runs on the interface task, possibly
    // before return. Copy the borrowed reply before leaving the callback.
    Result sendRequest(const Frame& request, ResponseCallback cb, void* userCtx = nullptr);
    bool isReady();

    // ===================================================================================
    // CONVENIENCE HELPER METHODS
    // ===================================================================================

    // Read helper template (works for all register types with any arithmetic type)
    template<typename T>
    Result read(uint8_t slaveId, Modbus::RegisterType regType, uint16_t startAddr,
                uint16_t qty, T* dst, Modbus::ExceptionCode* rspExcep = nullptr);

    // Write helper template (works for COIL and HOLDING_REGISTER with any arithmetic type)
    template<typename T>
    Result write(uint8_t slaveId, Modbus::RegisterType regType, uint16_t startAddr,
                 uint16_t qty, const T* src, Modbus::ExceptionCode* rspExcep = nullptr);


private:
    ModbusInterface::IInterface& _interface;
    const TickType_t _waitTicks;
    bool _isInitialized = false;
    BinarySemaphore _completed;
    Exchange _slot{_completed};
};

// ===================================================================================
// TEMPLATE IMPLEMENTATIONS FOR READ/WRITE HELPERS
// ===================================================================================

/* @brief Send read request and write response data & exception code (if any) to provided buffer
 * @tparam T Arithmetic type for the user buffer (bool, uint16_t, etc.)
 * @param slaveId Target slave ID
 * @param regType Register type (COIL, DISCRETE_INPUT, HOLDING_REGISTER, INPUT_REGISTER)
 * @param startAddr Starting address
 * @param qty Number of registers/coils to read
 * @param dst Buffer to store the read values (should have at least `qty` elements)
 * @param rspExcep Pointer to exception response
 * @return Result code (SUCCESS = transaction succeeded with slave response, check rspExcep for Modbus exceptions)
 * @note For coils: values are 0 or 1. For registers: values are clamped to T's max if sizeof(T) < 2 bytes.
 * @note Floating-point types: Values are truncated (not rounded) when converting from uint16_t. E.g., 123 → 123.0
 * @note IMPORTANT: make sure your buffer size is at least equal to `qty`! The method has no way to enforce this.
 */
template<typename T>
Client::Result Client::read(uint8_t slaveId, Modbus::RegisterType regType, uint16_t startAddr,
                            uint16_t qty, T* dst, Modbus::ExceptionCode* rspExcep) {
    static_assert(std::is_arithmetic<T>::value, "Client::read() only works with arithmetic types (bool, int, float, etc.)");

    // Validate parameters
    if (!dst || qty == 0) {
        return Error(ERR_INVALID_FRAME, "invalid buffer or quantity");
    }

    Frame frame;
    frame.type = Modbus::REQUEST;
    frame.slaveId = slaveId;
    frame.regAddress = startAddr;
    frame.regCount = qty;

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

    // Send request synchronously
    Result res = sendRequest(frame, frame);

    // Handle transport result
    if (res != SUCCESS) {
        if (rspExcep) *rspExcep = Modbus::NULL_EXCEPTION;
        return Error(res);
    }

    // Transport success - check for Modbus exception
    if (frame.exceptionCode != Modbus::NULL_EXCEPTION) {
        if (rspExcep) *rspExcep = frame.exceptionCode;
        return Success(); // Transport OK, but Modbus exception
    }

    // Valid response with data - extract based on type
    if (regType == Modbus::COIL || regType == Modbus::DISCRETE_INPUT) {
        // For coils: extract each bit as T (0 or 1)
        for (uint16_t i = 0; i < qty; i++) {
            dst[i] = frame.getCoil(i) ? static_cast<T>(1) : static_cast<T>(0);
        }
    } else {
        // For registers: copy with clamping if needed
        for (uint16_t i = 0; i < qty; i++) {
            uint16_t val = frame.getRegister(i);

            // Clamp if T cannot contain uint16_t
            if constexpr (std::numeric_limits<T>::max() < std::numeric_limits<uint16_t>::max()) {
                if (val > std::numeric_limits<T>::max()) {
                    dst[i] = std::numeric_limits<T>::max();
                    continue;
                }
            }

            dst[i] = static_cast<T>(val);
        }
    }

    if (rspExcep) *rspExcep = Modbus::NULL_EXCEPTION;
    return Success();
}

/* @brief Send write request from provided buffer, write exception code (if any) to provided buffer
 * @tparam T Arithmetic type for the buffer (bool, int8_t, uint16_t, float, etc.)
 * @param slaveId Target slave ID
 * @param regType Register type (COIL or HOLDING_REGISTER only)
 * @param startAddr Starting address
 * @param qty Number of registers/coils to write
 * @param src Buffer containing values to write (should have at least `qty` elements - values will be clamped to bool/uint16_t range if needed)
 * @param rspExcep Optional pointer to store exception code from response
 * @return Result code (SUCCESS = transaction succeeded with slave response, check rspExcep for Modbus exceptions)
 * @note For coils: values > 0 are considered as `true` state. For registers: values are clamped to UINT16_MAX if needed.
 * @note If using signed numbers, negative write values will be clamped to 0.
 * @note Returns ERR_INVALID_FRAME for a quantity above the Modbus maximum, or a NaN value.
 * @note Floating-point types: Values are truncated (not rounded) when converting to uint16_t. E.g., 123.7 → 123
 * @note IMPORTANT: make sure your buffer size is at least equal to `qty`! The method has no way to enforce this.
 */
template<typename T>
Client::Result Client::write(uint8_t slaveId, Modbus::RegisterType regType, uint16_t startAddr,
                             uint16_t qty, const T* src, Modbus::ExceptionCode* rspExcep) {
    static_assert(std::is_arithmetic<T>::value, "Client::write() only works with arithmetic types (bool, int, float, etc.)");

    // Validate parameters
    if (!src || qty == 0) {
        return Error(ERR_INVALID_FRAME, "invalid buffer or quantity");
    }

    // Only COIL and HOLDING_REGISTER can be written
    if (regType != Modbus::COIL && regType != Modbus::HOLDING_REGISTER) {
        return Error(ERR_INVALID_FRAME, "register type not writable");
    }

    // Quantity within the Modbus maximum (values are then written straight to the frame)
    const size_t maxQty = (regType == Modbus::COIL) ? Modbus::MAX_COILS_WRITE : Modbus::MAX_REGISTERS_WRITE;
    if (qty > maxQty) {
        return Error(ERR_INVALID_FRAME, "quantity exceeds the Modbus maximum");
    }

    // NaN has no register or coil value
    if constexpr (std::is_floating_point<T>::value) {
        for (uint16_t i = 0; i < qty; i++) {
            if (std::isnan(src[i])) return Error(ERR_INVALID_FRAME, "NaN value");
        }
    }

    Frame frame;
    frame.type = Modbus::REQUEST;
    frame.slaveId = slaveId;
    frame.regAddress = startAddr;
    frame.regCount = qty;

    // Set function code and data based on quantity and type
    if (regType == Modbus::COIL) {
        if (qty == 1) {
            frame.fc = Modbus::WRITE_COIL;
        } else {
            frame.fc = Modbus::WRITE_MULTIPLE_COILS;
        }

        // Convert T to coil states (0 or 1) - no cast, just check != 0
        for (uint16_t i = 0; i < qty; i++) {
            const bool coil = src[i] != 0;
            frame.setCoils(&coil, 1, i);
        }
    } else { // HOLDING_REGISTER
        if (qty == 1) {
            frame.fc = Modbus::WRITE_REGISTER;
        } else {
            frame.fc = Modbus::WRITE_MULTIPLE_REGISTERS;
        }

        // Convert T to uint16_t for registers with clamping
        for (uint16_t i = 0; i < qty; i++) {
            T val = src[i];
            uint16_t& reg = frame.data[i];

            // Clamp negative signed numbers to 0
            if constexpr (std::is_signed<T>::value) {
                if (val < 0) {
                    reg = 0;
                    continue;
                }
            }

            // Clamp to UINT16_MAX for > 16-bit types
            if constexpr (std::numeric_limits<T>::max() > std::numeric_limits<uint16_t>::max()) {
                if (val > std::numeric_limits<uint16_t>::max()) {
                    reg = std::numeric_limits<uint16_t>::max();
                    continue;
                }
            }

            reg = static_cast<uint16_t>(val);
        }
    }

    // Send request synchronously
    Result res = sendRequest(frame, frame);

    // Handle transport result
    if (res != SUCCESS) {
        if (rspExcep) *rspExcep = Modbus::NULL_EXCEPTION;
        return Error(res);
    }

    // Transport success - check for Modbus exception
    if (frame.exceptionCode != Modbus::NULL_EXCEPTION) {
        if (rspExcep) *rspExcep = frame.exceptionCode;
        return Success(); // Transport OK, but Modbus exception
    }

    // Write successful
    if (rspExcep) *rspExcep = Modbus::NULL_EXCEPTION;
    return Success();
}

} // namespace Modbus