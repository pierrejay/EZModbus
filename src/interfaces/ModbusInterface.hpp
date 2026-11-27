/**
 * @file ModbusInterface.hpp
 * @brief Modbus interface abstract class
 */

#pragma once

#include "core/ModbusCore.h"
#include "core/ModbusCodec.hpp"
#include "utils/ModbusDebug.hpp"

namespace ModbusInterface {

    class IInterface;

    /* @brief Receive callback type (function ptr + context to avoid dynamic allocations)
     * @param frame The frame to process
     * @param exchangeId The exchange the frame belongs to (pass it back with the response to a request)
     * @param ctx   User context pointer (passed back as-is)
     * @note Validity of the frame is guaranteed ONLY until the callback returns
     */
    using RcvCallbackFn = void (*)(const Modbus::Frame& frame, uint32_t exchangeId, void* ctx);
    struct RcvCallback {
        RcvCallbackFn fn = nullptr;
        void* ctx = nullptr;
    };

    class IInterface {
    public:

        // Define max number of registered callbacks stored
        // (number of instances of applications like ModbusClient & ModbusServer
        // that can share the same interface)
        static constexpr uint8_t MAX_RCV_CALLBACKS = 5; 

        // Result of a Modbus operation
        enum Result {
            SUCCESS,
            NODATA,
            ERR_INIT_FAILED,
            ERR_INVALID_FRAME,
            ERR_BUSY,
            ERR_RX_FAILED,
            ERR_SEND_FAILED,
            ERR_INVALID_MSG_TYPE,
            ERR_INVALID_TRANSACTION_ID,
            ERR_TIMEOUT,
            ERR_INVALID_ROLE,
            ERR_ADD_CALLBACK_BUSY,
            ERR_TOO_MANY_CALLBACKS,
            ERR_NO_CALLBACKS,
            ERR_NOT_INITIALIZED,
            ERR_CONNECTION_FAILED,
            ERR_CONFIG_FAILED
        };
        static constexpr const char* toString(Result result) {
            switch (result) {
                case SUCCESS: return "success";
                case NODATA: return "no data to process";
                case ERR_INIT_FAILED: return "init failed";
                case ERR_INVALID_FRAME: return "invalid frame";
                case ERR_BUSY: return "busy";
                case ERR_RX_FAILED: return "RX error";
                case ERR_SEND_FAILED: return "send failed";
                case ERR_INVALID_MSG_TYPE: return "invalid message type";
                case ERR_INVALID_TRANSACTION_ID: return "transaction id mismatch";
                case ERR_TIMEOUT: return "timeout";
                case ERR_INVALID_ROLE: return "invalid role";
                case ERR_ADD_CALLBACK_BUSY: return "callback store is busy";
                case ERR_TOO_MANY_CALLBACKS: return "too many callbacks stored";
                case ERR_NO_CALLBACKS: return "no callbacks stored";
                case ERR_NOT_INITIALIZED: return "interface not initialized";
                case ERR_CONNECTION_FAILED: return "connection failed";
                case ERR_CONFIG_FAILED: return "configuration failed";
                default: return "unknown error";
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

        /* @brief TX result callback type
         * @param result The result of the TX operation
         * @param ctx Internal context pointer
         * @note Called from rxTxTask context when TX operation completes, or from the caller of
         *       sendFrame() when it fails at once
         */
        using TxResultCallback = void (*)(Result result, void* ctx);

        virtual ~IInterface() = default;
        
        /* @brief Initialize the interface
         * @return The result of the operation
         */
        virtual Result begin() = 0;

        /* @brief Send a frame with TX callback
         * @param frame The frame to send
         * @param exchangeId The exchange the frame belongs to (a response: the ID its request was
         *        received with)
         * @param txCallback Callback to call when TX completes (optional)
         * @param ctx Internal context pointer passed to callback (optional)
         * @return The result of the operation
         * @note Contract: each call invokes txCallback exactly once, whatever the result (before
         *       returning when it fails at once, from the interface task otherwise)
         * @note Contract: txCallback returns before the response to this frame is delivered to the
         *       receive callbacks (Client & Bridge drop a response whose request's TX result isn't back)
         * @note Contract: a response is delivered with the exchange ID its request was sent with
         * @note Client side, interfaces tracking the exchange (TCP, RTU): the request is sent with the
         *       ID claimExchange() returned, until release(); meanwhile, other requesters get ERR_BUSY
         *       and don't receive its response. A frame whose exchange isn't active is refused
         */
        virtual Result sendFrame(const Modbus::Frame& frame, uint32_t exchangeId,
                                 TxResultCallback txCallback = nullptr, void* ctx = nullptr) = 0;

        /* @brief Check if the interface is ready to transmit a frame
         * @return true if the interface is ready, false otherwise
         */
        virtual bool isReady() = 0;
        
        /* @brief Abort current transaction (transport cleanup, called by release())
         * @note Called when a request is given up (timeout, destruction while active)
         * @note Default implementation is no-op for stateless transports
         * @note Contract: short & non-blocking, never calls the application back nor takes its
         *       locks (the Client releases under its own mutex)
         */
        virtual void abortCurrentTransaction() {};

        /* @brief Client side: claim the exchange of a request, before sending it
         * @param ctx The requester (gets the response)
         * @return The exchange ID to send the request with, 0 if another requester holds the
         *         interface (ERR_BUSY)
         * @note Claimed before the requester arms its timeout: a timeout can always release it
         * @note Interfaces not tracking the exchange (custom ones): a new ID, the interface isn't held
         */
        uint32_t claimExchange(void* ctx) {
            Lock guard(_exchangeMutex);
            if (_tracksExchange && _exchangeId != 0) return 0;
            if (++_lastExchangeId == 0) _lastExchangeId = 1; // Wraps around, skipping 0
            if (_tracksExchange) {
                _exchangeId = _lastExchangeId;
                _exchangeCtx = ctx;
            }
            return _lastExchangeId;
        }

        /* @brief Client side: end of the requester's exchange
         * @param exchangeId The ID claimExchange() returned
         * @param abort True if the request is given up (timeout, destruction while active): what's
         *        left of it (frame not sent yet, response awaited) is aborted before another
         *        requester can claim the interface. False once it completed (response, TX failure)
         * @note No effect unless exchangeId is the active exchange (a requester can't release nor
         *       abort another's); interfaces not tracking the exchange: only the abort, if requested
         */
        void release(uint32_t exchangeId, bool abort) {
            Lock guard(_exchangeMutex);
            if (!_tracksExchange) {
                if (abort) abortCurrentTransaction();
                return;
            }
            if (exchangeId == 0 || exchangeId != _exchangeId) return;
            if (abort) abortCurrentTransaction(); // Before another requester can claim
            _exchangeId = 0;
            _exchangeCtx = nullptr;
        }

        /* @brief Server side: check that the request of an exchange can still be answered
         * @param exchangeId The ID the request was received with
         * @return False if its transaction is closed (e.g. connection lost) or already answered: the
         *         answer would be dropped
         * @note Default: true (interfaces without transactions)
         */
        virtual bool isExchangeOpen(uint32_t exchangeId) { return true; }

        /* @brief Wait until no TX result callback registered with a context is pending or running
         * @param ctx The context passed to sendFrame() (application destruction)
         * @note Default implementation for interfaces calling TX callbacks from sendFrame() only
         */
        virtual void waitTxCallbackDone(void* ctx) {};

        /* @brief Get the role of the interface
         * @return The role of the interface
         */
        Modbus::Role getRole() const {
            return _role;
        }

        /* @brief Set a callback for spontaneous messages
         * @param callback The callback to call when a message is received
         * @return The result of the operation
         */
        Result setRcvCallback(RcvCallbackFn fn, void* ctx = nullptr) {
            if (!fn) return Error(ERR_INVALID_FRAME, "null callback");
            Lock guard(_callbackMutex, 0);  // Try-lock sans attente
            if (!guard.isLocked()) return Error(ERR_ADD_CALLBACK_BUSY);

            for (auto& cb : _rcvCallbacks) {
                if (!cb.fn) {
                    cb.fn = fn;
                    cb.ctx = ctx;
                    return Success();
                }
            }
            return Error(ERR_TOO_MANY_CALLBACKS);
        }

        /* @brief Remove the callbacks registered with a context (application destruction)
         * @param ctx The context the callbacks were registered with
         * @note Waits for a callback being called to return: must not be called from a callback
         */
        void removeRcvCallbacks(void* ctx) {
            Lock guard(_callbackMutex);
            for (auto& cb : _rcvCallbacks) {
                if (cb.fn && cb.ctx == ctx) cb = RcvCallback{};
            }
        }

        /* @brief Notify all callbacks for a spontaneous message
         * @param frame The frame to notify
         * @param exchangeId The exchange the frame belongs to
         * @return The result of the operation
         * @note Client side, interfaces tracking the exchange: only the requester of the active
         *       exchange gets the response, and only if it belongs to it
         */
        Result notifyCallbacks(const Modbus::Frame& frame, uint32_t exchangeId) {
            Lock guard(_callbackMutex);  // Lock with max timeout
            const bool toRequester = (_role == Modbus::MASTER && _tracksExchange);
            void* requester = nullptr;
            if (toRequester) {
                Lock exGuard(_exchangeMutex);
                if (exchangeId == 0 || exchangeId != _exchangeId) return Error(ERR_NO_CALLBACKS, "response to an ended exchange");
                requester = _exchangeCtx;
            }
            bool hasCallback = false;
            for (const auto& cb : _rcvCallbacks) {
                if (cb.fn && (!toRequester || cb.ctx == requester)) {
                    hasCallback = true;
                    cb.fn(frame, exchangeId, cb.ctx);
                    Modbus::Debug::LOG_MSG("Callback notified");
                }
            }
            return hasCallback ? Success() : Error(ERR_NO_CALLBACKS);
        }

        /* @brief Get the catch all slave IDs flag
         * @return true if the catch all slave IDs flag is set, false otherwise
         */
        inline bool checkCatchAllSlaveIds() const {
            return _catchAllSlaveIds;
        }

        /* @brief Get the extended slave IDs flag
         * @return true if slave IDs above the RTU limit (up to 255) are valid on this interface
         */
        inline bool checkExtendedSlaveIds() const {
            return _extendedSlaveIds;
        }

    protected:

        // Client side exchange, for the derived classes that track it (_tracksExchange set in their
        // constructor). _exchangeMutex is taken last: lock order requester's lock, TX lock, exchange,
        // abort's own locks.

        /* @brief Check that an exchange ID is the active one (a frame of an ended exchange isn't sent) */
        bool isActiveExchange(uint32_t exchangeId) {
            Lock guard(_exchangeMutex);
            return exchangeId != 0 && exchangeId == _exchangeId;
        }

        /* @brief The active exchange ID, 0 if none */
        uint32_t activeExchange() {
            Lock guard(_exchangeMutex);
            return _exchangeId;
        }

        bool _tracksExchange = false;
        uint32_t _exchangeId = 0;       // Active exchange, 0 if none
        void* _exchangeCtx = nullptr;   // Its requester
        uint32_t _lastExchangeId = 0;   // Last ID given (wraps around, skipping 0)
        Mutex _exchangeMutex;

        // Callback for spontaneous messages & lock to protect against concurrent access
        // (derived interfaces only call them through notifyCallbacks(): removeRcvCallbacks() relies on it)
        std::array<RcvCallback, MAX_RCV_CALLBACKS> _rcvCallbacks;
        Mutex _callbackMutex; 
        Modbus::Role _role;
        bool _catchAllSlaveIds = false; // Can be overridden by the derived class to ignore Slave ID field (especially TCP server)
        bool _extendedSlaveIds = false; // Can be overridden by the derived class to accept slave IDs up to 255 (TCP Unit IDs)

    }; // class IInterface

} // namespace ModbusInterface
