#pragma once

#include "core/ModbusCodec.hpp"
#include "core/ModbusRequestToken.hpp"

namespace Modbus {

inline TickType_t timeoutTicks(uint32_t ms) {
    const uint64_t ticks = (uint64_t(ms) + portTICK_PERIOD_MS - 1) / portTICK_PERIOD_MS;
    return ticks >= portMAX_DELAY ? portMAX_DELAY - 1 : TickType_t(ticks ? ticks : 1);
}

// A Client supplies a semaphore and may resubmit from a callback. A relay
// instead borrows its original request until its callback returns.
class Exchange {
public:
    enum Result {
        SUCCESS, PENDING, ERR_INVALID_FRAME, ERR_BUSY, ERR_TX_FAILED,
        ERR_TIMEOUT,          // No answer within the interface budget after TX
        ERR_INVALID_RESPONSE, ERR_NOT_INITIALIZED, ERR_INIT_FAILED,
        ERR_CONNECTION_LOST, // TX completed, the outcome on the device is unknown
        ERR_WAIT_TIMEOUT,     // Caller detached, a committed write may still execute
        CANCELLED,            // Upstream transaction expired before TX
        ERR_EXCEPTION         // Client read/write only. Raw exchanges deliver the response.
    };
    using ResponseCallback = void (*)(Result, const Frame*, void*);

    Exchange() = default;
    explicit Exchange(BinarySemaphore& signal) : completed(&signal) {}
    Exchange(const Exchange&) = delete;
    Exchange& operator=(const Exchange&) = delete;

private:
    friend class ExchangeQueue;
    friend class Bridge;
    Frame frame;
    RequestToken upstream;
    BinarySemaphore* completed = nullptr;
    Result result = Result::PENDING;
    ResponseCallback callback = nullptr;
    void* context = nullptr;
    const void* owner = this; // Requester. A Bridge sets itself on all its relays.
    bool busy = false;
    bool delivering = false;
    bool closed = false;
};

// Multiple producers, one interface task. Requesters take turns, so a Bridge holding
// several slots cannot starve a Client. Each keeps its own submission order.
// The mutex protects slot ownership. The
// callback may borrow a relay's frame until deliver() releases it. No transport
// I/O, blocking wait or application callback under that mutex.
class ExchangeQueue {
    using Result = Exchange::Result;
    using ResponseCallback = Exchange::ResponseCallback;
public:
    static constexpr size_t Capacity = 8;

    explicit ExchangeQueue(TickType_t responseTicks) : timeout(responseTicks) {}

    // One borrower per Exchange, bound to this queue.
    bool submit(Exchange& slot, const Frame& request, ResponseCallback cb = nullptr,
                void* ctx = nullptr, RequestToken upstream = {}) {
        Lock guard(mutex);
        if (slot.closed) return false;
        if (!slot.completed) {
            if (!cb || slot.delivering) return false;
            // A disconnected relay can lend its storage to a new connection.
            // If already on the wire, the old transaction still owns the bus.
            if (slot.busy && !slot.upstream.valid()) {
                unlink(slot);
                slot.busy = false;
            }
        }
        if (slot.busy || count == Capacity) return false;
        if (!cb) slot.completed->tryTake();
        slot.frame = request;
        slot.upstream = upstream;
        slot.callback = cb;
        slot.context = ctx;
        slot.result = Result::PENDING;
        slot.busy = true;
        enqueue(slot);
        return true;
    }

    // Only the accepted blocking caller can collect this slot. Keep it busy
    // through publication until that caller has rejoined the publisher.
    Result wait(Exchange& slot, TickType_t ticks, Frame& response) {
        slot.completed->take(ticks);
        Lock guard(mutex);
        if (slot.result == Result::PENDING) {
            unlink(slot);
            slot.result = Result::ERR_WAIT_TIMEOUT;
        }
        if (slot.result == Result::SUCCESS) response = slot.frame;
        slot.busy = false;
        return slot.result;
    }

    // Stop the whole owner under one lock before joining the sole interface
    // callback. The temporary semaphore lives through the final give().
    void close(Exchange& slot) { close(&slot, 1); }

    template<class Slot>
    void close(Slot* slots, size_t size) {
        BinarySemaphore joined;
        joined.tryTake();
        bool wait = false;
        {
            Lock guard(mutex);
            for (size_t i = 0; i < size; ++i) {
                Exchange& slot = slots[i];
                slot.closed = true;
                // A new requester may reuse this address as soon as close returns.
                if (lastOwner == slot.owner) lastOwner = nullptr;
                if (slot.busy) unlink(slot);
                if (slot.delivering) {
                    slot.completed = &joined;
                    wait = true;
                }
            }
        }
        if (wait) {
            joined.take();
            Lock guard(mutex);
        }
    }

    // A nonblocking post under the lock serializes producers with the
    // consumer. If the event queue is full, the task is already runnable.
    template<class Post>
    void wake(Post post) {
        Lock guard(mutex);
        if (!wakePending) wakePending = post();
    }

    void wakeConsumed() {
        Lock guard(mutex);
        wakePending = false;
    }

    // Interface task only, from here down. Encode directly into the
    // transport's buffer before releasing the slot lock.
    bool prepareTx(ByteBuffer& tx) { return prepareTx(tx, ModbusCodec::RTU::encode); }

    template<class Encoder>
    bool prepareTx(ByteBuffer& tx, Encoder encode) {
        Delivery done;
        {
            Lock guard(mutex);
            if (meta.type != NULL_MSG || !count) return false;
            const size_t index = nextTurn();
            active = queue[index];
            remove(index);
            const Frame& request = active->frame;
            if (request.type != REQUEST || encode(request, tx) != ModbusCodec::SUCCESS) {
                done = finish(Result::ERR_INVALID_FRAME);
            } else if (!active->upstream.valid()) {
                // RTU commits here. TCP checks again after connecting. The
                // transport has not seen these bytes or started I/O.
                done = finish(Result::CANCELLED);
            } else {
                meta = FrameMeta(request);
                endTurn(active->owner); // Dropped requests do not use up a turn
                return true;
            }
            tx.clear();
        }
        deliver(done);
        yieldAfterBurst();
        return false;
    }

    // TCP connection setup can block for seconds after encoding. A detached
    // slot stays detached even if its owner submits again at the same address.
    bool commitSend() {
        Lock guard(mutex);
        return active && active->upstream.valid();
    }

    // Only the interface task changes the wire state.
    bool waitingForReply() const { return awaitingReply; }

    // Called exactly once after each successful prepareTx(), before handling RX.
    void transmitted(bool success, TickType_t now, bool extendedSlaveIds) {
        Delivery done;
        Frame echo;
        {
            Lock guard(mutex);
            if (!success) {
                done = finish(active && !active->upstream.valid() ? Result::CANCELLED : Result::ERR_TX_FAILED);
            }
            else if (!extendedSlaveIds && isBroadcastId(meta.slaveId)) {
                echo.type = RESPONSE;
                echo.slaveId = meta.slaveId;
                echo.fc = meta.fc;
                echo.regAddress = meta.regAddress;
                echo.regCount = meta.regCount;
                done = finish(Result::SUCCESS, &echo);
            } else {
                sentAt = now;
                awaitingReply = true;
                immediate = 0;
                return;
            }
        }
        deliver(done);
        yieldAfterBurst();
    }

    // Interface task only. A closed TCP connection cannot deliver a reply.
    // The write may have reached the device. Never enqueue it again.
    void connectionLost() {
        Delivery done;
        {
            Lock guard(mutex);
            if (!awaitingReply) return;
            done = finish(Result::ERR_CONNECTION_LOST);
        }
        deliver(done);
    }

    // The decoder owns reply until this call returns. Restore request metadata in
    // place so a callback can resubmit without overwriting the response it sees.
    void receive(Frame& reply, TickType_t now) {
        Delivery done;
        {
            Lock guard(mutex);
            if (!awaitingReply) return;
            if (expired(now)) done = finish(Result::ERR_TIMEOUT);
            else if (reply.type != RESPONSE || reply.slaveId != meta.slaveId || reply.fc != meta.fc) return;
            else if (!validateReply(reply)) done = finish(Result::ERR_INVALID_RESPONSE);
            else {
                // Reads omit the address and may pad coils. Exceptions omit both fields.
                reply.regAddress = meta.regAddress;
                reply.regCount = meta.regCount;
                done = finish(Result::SUCCESS, &reply);
            }
        }
        deliver(done);
    }

    // Bound the task's sleep even when there are no UART events.
    TickType_t poll(TickType_t now, TickType_t maxSleep) {
        Delivery done;
        {
            Lock guard(mutex);
            if (!awaitingReply) {
                if (!count) immediate = 0;
                return count ? 0 : maxSleep;
            }
            if (!expired(now)) return std::min(maxSleep, TickType_t(timeout - (now - sentAt)));
            done = finish(Result::ERR_TIMEOUT);
        }
        deliver(done);
        Lock guard(mutex);
        return count ? 0 : maxSleep;
    }

private:
    struct Delivery {
        Exchange* slot = nullptr;
        ResponseCallback callback = nullptr;
        void* context = nullptr;
        Result result = Result::PENDING;
        const Frame* reply = nullptr;
    };
    Mutex mutex;
    Exchange* queue[Capacity]{};
    size_t count = 0;
    Exchange* active = nullptr;
    const void* lastOwner = nullptr;
    FrameMeta meta; // Nonempty until the bus is free, even if the caller detached.
    const TickType_t timeout;
    TickType_t sentAt = 0;
    bool awaitingReply = false;
    bool wakePending = false;
    uint8_t immediate = 0;

    // An immediate failure, cancellation or broadcast can resubmit itself
    // forever. Give the idle task a tick after a full burst, outside the lock.
    void yieldAfterBurst() {
        if (++immediate == Capacity) {
            immediate = 0;
            vTaskDelay(1);
        }
    }

    // The first request from anyone but the last requester served, else the first.
    size_t nextTurn() const {
        for (size_t i = 0; i < count; ++i) {
            if (queue[i]->owner != lastOwner) return i;
        }
        return 0;
    }

    // The last requester served already had its turn: a request from anyone else goes
    // ahead of what it still has waiting. Otherwise in order of arrival.
    void enqueue(Exchange& slot) {
        size_t index = count;
        if (slot.owner != lastOwner) {
            for (index = 0; index < count && queue[index]->owner != lastOwner;) ++index;
        }
        for (size_t i = count++; i > index; --i) queue[i] = queue[i - 1];
        queue[index] = &slot;
    }

    // The other requests of the requester just served go behind everyone else,
    // in the same order. A waiting requester lets each other one pass once at most.
    void endTurn(const void* owner) {
        lastOwner = owner;
        size_t end = count;
        for (size_t i = 0; i < end;) {
            Exchange* slot = queue[i];
            if (slot->owner != owner) {
                ++i;
                continue;
            }
            remove(i);
            queue[count++] = slot;
            --end;
        }
    }

    void remove(size_t index) {
        for (size_t i = index + 1; i < count; ++i) queue[i - 1] = queue[i];
        queue[--count] = {};
    }

    void unlink(Exchange& slot) {
        if (active == &slot) {
            active = nullptr;
        } else {
            for (size_t i = 0; i < count; ++i) {
                if (queue[i] == &slot) {
                    remove(i);
                    break;
                }
            }
        }
    }

    bool expired(TickType_t now) const { return TickType_t(now - sentAt) >= timeout; }

    bool validateReply(const Frame& reply) const {
        if (reply.exceptionCode != NULL_EXCEPTION) return true;
        switch (meta.fc) {
            case WRITE_REGISTER:
            case WRITE_COIL:
                return reply.regAddress == meta.regAddress &&
                       (!active || reply.data[0] == active->frame.data[0]);
            case WRITE_MULTIPLE_REGISTERS:
            case WRITE_MULTIPLE_COILS:
                return reply.regAddress == meta.regAddress && reply.regCount == meta.regCount;
            default:
                return hasRequestedCount(meta, reply);
        }
    }

    // Under mutex, decide once who owns the outcome. The single interface task never
    // starts a second delivery before the first one returns.
    Delivery finish(Result result, Frame* reply = nullptr) {
        Exchange* slot = active;
        active = nullptr;
        meta.clear();
        awaitingReply = false;
        if (!slot) return {};
        if (slot->callback) {
            slot->busy = false;
            slot->delivering = true;
            return {slot, slot->callback, slot->context, result, reply};
        }
        if (reply) slot->frame = *reply;
        slot->result = result;
        slot->completed->give();
        return {};
    }

    void deliver(const Delivery& done) {
        if (!done.callback) return;
        done.callback(done.result, done.reply, done.context);
        Lock guard(mutex);
        done.slot->delivering = false;
        if (done.slot->closed) {
            done.slot->completed->give();
            done.slot->completed = nullptr;
        }
    }
};

} // namespace Modbus
