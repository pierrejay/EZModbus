#pragma once

#include <core/ModbusCore.h>
#include <core/ModbusCodec.hpp>
#include <interfaces/ModbusInterface.hpp>
#include <utils/ModbusDebug.hpp>
#include <core/ModbusTypes.hpp>
#include <functional>
#include <memory>
#include <queue>

namespace ModbusInterface {

class Dummy : public IInterface {
public:

    // ===================================================================================
    // CONSTRUCTOR & PUBLIC METHODS
    // ===================================================================================

    Dummy() { _role = Modbus::SLAVE; };
    virtual ~Dummy() = default;

    Result begin() override { return Result::SUCCESS; }
    
    // Method from the abstract class
    Result sendFrame(const Modbus::Frame& frame, uint32_t exchangeId, TxResultCallback txCallback, void* ctx) override { 
        Modbus::Debug::LOG_FRAME(frame, "Received frame from bridge");
        rcvFrames.push(frame);
        lastSentExchangeId = exchangeId;
        if (txCallback) txCallback(Result::SUCCESS, ctx);
        return Result::SUCCESS; 
    }
    
    // Method to inject a frame in the bridge. Master side: a response goes with the exchange of
    // the last request sent, unless another one is given
    void transmitFrame(const Modbus::Frame& frame, uint32_t exchangeId = 0) { 
        Modbus::Debug::LOG_FRAME(frame, "Transmitting frame to bridge"); 
        if (exchangeId == 0 && _role == Modbus::MASTER) exchangeId = lastSentExchangeId;
        notifyCallbacks(frame, exchangeId); 
    }
    
    bool isReady() override { return true; }

    uint32_t lastSentExchangeId = 0; // Exchange ID the last frame was sent with

    // Number of receive callbacks registered by applications
    size_t callbackCount() const {
        size_t n = 0;
        for (const auto& cb : _rcvCallbacks) if (cb.fn) n++;
        return n;
    }

    // Method to fetch the last received frame
    bool getReceivedFrame(Modbus::Frame& frame) {
        if (rcvFrames.empty()) {
            return false;
        }
        frame = rcvFrames.front();
        rcvFrames.pop();
        return true;
    }

private:
    std::queue<Modbus::Frame> rcvFrames; // Queue to store received frames

};

} // namespace ModbusInterface 