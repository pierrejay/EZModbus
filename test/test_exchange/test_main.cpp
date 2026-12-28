#include <unity.h>
#include <map>
#include <optional>
#include "../host.hpp"
#include "drivers/ModbusUARTTiming.hpp"
#include "apps/ModbusClient.cpp"
#include "apps/ModbusBridge.hpp"

using namespace Modbus;
using Result = Client::Result;

namespace {
Frame request(uint16_t address = 7) {
    Frame f;
    f.type = REQUEST;
    f.slaveId = 1;
    f.fc = READ_HOLDING_REGISTERS;
    f.regAddress = address;
    f.regCount = 1;
    return f;
}

Frame response(uint16_t value = 42) {
    Frame f = request(0);
    f.type = RESPONSE;
    f.data[0] = value;
    return f;
}

struct LocalExchange : Exchange {
    BinarySemaphore done;
    LocalExchange() : Exchange(done) {}
};

struct Bus {
    ExchangeQueue q{50};
    uint8_t bytes[ModbusCodec::RTU::MAX_FRAME_SIZE];
    ByteBuffer tx{bytes, sizeof(bytes)};
    void receive(Frame reply, TickType_t now) { q.receive(reply, now); }
    void start(uint16_t address, TickType_t now = 0) {
        TEST_ASSERT_TRUE(q.prepareTx(tx));
        Frame decoded;
        TEST_ASSERT_EQUAL(ModbusCodec::SUCCESS, ModbusCodec::RTU::decode(tx, decoded, REQUEST));
        TEST_ASSERT_EQUAL(address, decoded.regAddress);
        q.transmitted(true, now, false);
    }
};

void disconnect_and_transaction_expiry_revoke_only_their_request() {
    ModbusHAL::ConnectionRequests<2> watches;
    auto* a = watches.bind(10, 1);
    auto* b = watches.bind(11, 2);
    RequestToken first{a, 1}, second{b, 2};
    TEST_ASSERT_TRUE(first.valid() && second.valid());
    TEST_ASSERT_NULL(watches.bind(12, 3));
    watches.disconnect(10);
    TEST_ASSERT_FALSE(first.valid());
    TEST_ASSERT_TRUE(second.valid());
    RequestToken replacement{watches.bind(12, 3), 3};
    TEST_ASSERT_EQUAL_PTR(a, replacement.source);
    a->revoke(1); // Late cleanup of the old transaction
    TEST_ASSERT_TRUE(replacement.valid());
    TEST_ASSERT_FALSE(first.valid());
    b->revoke(2); // Server safety timeout or queued response
    TEST_ASSERT_FALSE(second.valid());
    TEST_ASSERT_TRUE(replacement.valid());
}

void fifo_and_unread_completion() {
    Bus bus;
    LocalExchange a, b;
    TEST_ASSERT_TRUE(bus.q.submit(a, request(1)));
    TEST_ASSERT_TRUE(bus.q.submit(b, request(2)));
    TEST_ASSERT_FALSE(bus.q.submit(a, request(3)));
    bus.start(1);
    TEST_ASSERT_FALSE(bus.q.prepareTx(bus.tx));
    bus.receive(response(101), 1);
    bus.start(2);
    bus.receive(response(102), 2);
    Frame out;
    TEST_ASSERT_TRUE(bus.q.wait(b, 0, out) == Result::SUCCESS);
    TEST_ASSERT_EQUAL(102, out.data[0]);
    TEST_ASSERT_TRUE(bus.q.wait(a, 0, out) == Result::SUCCESS);
    TEST_ASSERT_EQUAL(101, out.data[0]);
    TEST_ASSERT_EQUAL(1, out.regAddress);
}

void cancelled_write_never_reaches_wire() {
    Bus bus;
    LocalExchange a, c;
    bus.q.submit(a, request(1));
    {
        LocalExchange b;
        Frame write = request(2);
        write.fc = WRITE_REGISTER;
        TEST_ASSERT_TRUE(bus.q.submit(b, write));
        bus.q.submit(c, request(3));
        Frame out;
        TEST_ASSERT_TRUE(bus.q.wait(b, 0, out) == Result::ERR_WAIT_TIMEOUT);
    }
    bus.start(1);
    bus.receive(response(), 1);
    bus.start(3);
    bus.receive(response(), 2);
    TEST_ASSERT_FALSE(bus.q.prepareTx(bus.tx));
}

void destroy_during_tx() {
    Bus bus;
    {
        LocalExchange a;
        TEST_ASSERT_TRUE(bus.q.submit(a, request(1)));
        TEST_ASSERT_TRUE(bus.q.prepareTx(bus.tx));
        Frame out;
        TEST_ASSERT_TRUE(bus.q.wait(a, 0, out) == Result::ERR_WAIT_TIMEOUT);
    }
    bus.q.transmitted(true, 10, false);
    TEST_ASSERT_EQUAL(40, bus.q.poll(20, 100));
    bus.receive(response(), 21);
    TEST_ASSERT_EQUAL(100, bus.q.poll(22, 100));
}

void reuse_while_old_reply_pending() {
    Bus bus;
    LocalExchange slot;
    TEST_ASSERT_TRUE(bus.q.submit(slot, request(1)));
    bus.start(1);
    Frame out;
    TEST_ASSERT_TRUE(bus.q.wait(slot, 0, out) == Result::ERR_WAIT_TIMEOUT);
    TEST_ASSERT_TRUE(bus.q.submit(slot, request(2)));
    TEST_ASSERT_FALSE(bus.q.submit(slot, request(3)));
    TEST_ASSERT_FALSE(bus.q.prepareTx(bus.tx));
    bus.receive(response(101), 1);
    bus.start(2);
    bus.receive(response(102), 2);
    TEST_ASSERT_TRUE(bus.q.wait(slot, 0, out) == Result::SUCCESS);
    TEST_ASSERT_EQUAL(102, out.data[0]);
}

void published_response_survives_zero_wait() {
    Bus bus;
    LocalExchange slot;
    TEST_ASSERT_TRUE(bus.q.submit(slot, request()));
    bus.start(7);
    bus.receive(response(), 10);
    Frame out;
    TEST_ASSERT_TRUE(bus.q.wait(slot, 0, out) == Result::SUCCESS);
    TEST_ASSERT_EQUAL(42, out.data[0]);
    TEST_ASSERT_TRUE(bus.q.submit(slot, request()));
    bus.start(7);
    bus.receive(response(99), 1);
    TEST_ASSERT_TRUE(bus.q.wait(slot, 0, out) == Result::SUCCESS);
    TEST_ASSERT_EQUAL(99, out.data[0]);
}

void independent_transport_timeout_and_wrap() {
    Bus bus;
    LocalExchange a, b;
    TEST_ASSERT_TRUE(bus.q.submit(a, request(1)));
    TEST_ASSERT_TRUE(bus.q.submit(b, request(2)));
    bus.start(1, UINT32_MAX - 9);
    TEST_ASSERT_EQUAL(1, bus.q.poll(39, 100));
    TEST_ASSERT_EQUAL(0, bus.q.poll(40, 100));
    Frame out;
    TEST_ASSERT_TRUE(bus.q.wait(a, 0, out) == Result::ERR_TIMEOUT);
    bus.start(2, 45);
    bus.receive(response(), 95);
    TEST_ASSERT_TRUE(bus.q.wait(b, 0, out) == Result::ERR_TIMEOUT);
}

void full_then_remove_middle() {
    Bus bus;
    LocalExchange slots[ExchangeQueue::Capacity + 1];
    for (size_t i = 0; i < ExchangeQueue::Capacity; ++i) {
        TEST_ASSERT_TRUE(bus.q.submit(slots[i], request(i)));
    }
    Exchange& last = slots[ExchangeQueue::Capacity];
    TEST_ASSERT_FALSE(bus.q.submit(last, request(9)));
    Frame out;
    TEST_ASSERT_TRUE(bus.q.wait(slots[1], 0, out) == Result::ERR_WAIT_TIMEOUT);
    TEST_ASSERT_TRUE(bus.q.submit(last, request(9)));
    for (size_t i = 0; i < ExchangeQueue::Capacity; ++i) {
        if (i == 1) continue;
        bus.start(i);
        bus.receive(response(), 1);
    }
    bus.start(9);
    bus.receive(response(), 1);
}

void broadcast_acknowledges_tx_without_echoing_payload() {
    Bus bus;
    LocalExchange slot;
    for (auto fc : {WRITE_COIL, WRITE_REGISTER, WRITE_MULTIPLE_COILS, WRITE_MULTIPLE_REGISTERS}) {
        Frame write = request(42);
        write.slaveId = 0;
        write.fc = fc;
        if (fc == WRITE_MULTIPLE_COILS) write.regCount = 17;
        if (fc == WRITE_MULTIPLE_REGISTERS) write.regCount = 2;
        write.data[0] = 1;
        write.data[1] = 1;
        TEST_ASSERT_TRUE(bus.q.submit(slot, write));
        bus.start(42);
        Frame out;
        TEST_ASSERT_TRUE(bus.q.wait(slot, 0, out) == Result::SUCCESS);
        TEST_ASSERT_EQUAL(RESPONSE, out.type);
        TEST_ASSERT_EQUAL(0, out.slaveId);
        TEST_ASSERT_EQUAL(fc, out.fc);
        TEST_ASSERT_EQUAL(write.regAddress, out.regAddress);
        TEST_ASSERT_EQUAL(write.regCount, out.regCount);
        TEST_ASSERT_TRUE(out.data == Frame{}.data);
    }
}

void terminal_paths() {
    Bus bus;
    LocalExchange slot;
    Frame out;
    TEST_ASSERT_TRUE(bus.q.submit(slot, Frame{}));
    TEST_ASSERT_FALSE(bus.q.prepareTx(bus.tx));
    TEST_ASSERT_TRUE(bus.q.wait(slot, 0, out) == Result::ERR_INVALID_FRAME);
    TEST_ASSERT_TRUE(bus.q.submit(slot, request()));
    TEST_ASSERT_TRUE(bus.q.prepareTx(bus.tx));
    bus.q.transmitted(false, 0, false);
    TEST_ASSERT_TRUE(bus.q.wait(slot, 0, out) == Result::ERR_TX_FAILED);
    TEST_ASSERT_TRUE(bus.q.submit(slot, request()));
    bus.start(7);
    Frame wrong = response();
    wrong.slaveId = 2;
    bus.receive(wrong, 1);
    wrong.slaveId = 1;
    wrong.regCount = 2;
    bus.receive(wrong, 2);
    TEST_ASSERT_TRUE(bus.q.wait(slot, 0, out) == Result::ERR_INVALID_RESPONSE);
}

struct Capture {
    unsigned calls = 0;
    Result result = Result::PENDING;
    Frame reply;

    static void record(Result result, const Frame* reply, void* context) {
        auto& self = *static_cast<Capture*>(context);
        ++self.calls;
        self.result = result;
        self.reply = reply ? *reply : Frame{};
    }
};

void wake_signals_coalesce_until_consumed() {
    ExchangeQueue q(50);
    unsigned posts = 0;
    auto post = [&] { ++posts; return true; };
    for (unsigned i = 0; i < 25; ++i) q.wake(post);
    TEST_ASSERT_EQUAL(1, posts);
    q.wakeConsumed();
    q.wake([] { return false; }); // A full event queue must not suppress a later wake.
    q.wake(post);
    TEST_ASSERT_EQUAL(2, posts);
}

void abandoned_write_never_reaches_transport_and_next_runs() {
    ModbusHAL::ConnectionRequests<1> watches;
    Bus bus;
    LocalExchange local, relay;
    Capture abandoned, next;
    Frame write = request(10);
    write.fc = WRITE_REGISTER;
    write.data[0] = 123;
    TEST_ASSERT_TRUE(bus.q.submit(local, request(1)));
    bus.start(1);
    auto* a = watches.bind(10, 601);
    bus.q.submit(relay, write, Capture::record, &abandoned, {a, 601});
    watches.disconnect(10);
    auto* b = watches.bind(11, 602);
    a->revoke(601);
    bus.receive(response(), 1);
    Frame out;
    TEST_ASSERT_TRUE(bus.q.wait(local, 0, out) == Result::SUCCESS);
    TEST_ASSERT_FALSE(bus.q.prepareTx(bus.tx));
    TEST_ASSERT_TRUE(bus.tx.empty());
    TEST_ASSERT_EQUAL(1, abandoned.calls);
    TEST_ASSERT_TRUE(abandoned.result == Result::CANCELLED);
    TEST_ASSERT_EQUAL(NULL_MSG, abandoned.reply.type);
    TEST_ASSERT_TRUE(bus.q.submit(relay, request(12), Capture::record, &next, {b, 602}));
    bus.start(12, 2);
    bus.receive(response(456), 3);
    TEST_ASSERT_EQUAL(1, next.calls);
    TEST_ASSERT_EQUAL(456, next.reply.data[0]);
}

void cancellation_after_commit_keeps_bus_until_reply() {
    ModbusHAL::ConnectionRequests<1> watches;
    Bus bus;
    LocalExchange relay, local;
    Capture committed;
    auto* a = watches.bind(10, 601);
    bus.q.submit(relay, request(1), Capture::record, &committed, {a, 601});
    TEST_ASSERT_TRUE(bus.q.prepareTx(bus.tx));
    watches.disconnect(10);
    bus.q.transmitted(true, 1, false);
    TEST_ASSERT_TRUE(bus.q.submit(local, request(2)));
    TEST_ASSERT_FALSE(bus.q.prepareTx(bus.tx));
    bus.receive(response(101), 2);
    TEST_ASSERT_EQUAL(1, committed.calls);
    TEST_ASSERT_TRUE(committed.result == Result::SUCCESS);
    bus.start(2, 3);
    bus.receive(response(102), 4);
    Frame out;
    TEST_ASSERT_TRUE(bus.q.wait(local, 0, out) == Result::SUCCESS);
    TEST_ASSERT_EQUAL(102, out.data[0]);
}

void callback_resubmits_behind_waiter_and_keeps_reply() {
    Bus bus;
    LocalExchange a, b;
    struct Chain {
        Bus& bus;
        Exchange& slot;
        Capture first, next;
        bool accepted = false;
    } chain{bus, a};
    auto resubmit = [](Result result, const Frame* reply, void* ctx) {
        auto& chain = *static_cast<Chain*>(ctx);
        chain.accepted = chain.bus.q.submit(chain.slot, request(3), Capture::record, &chain.next);
        Capture::record(result, reply, &chain.first); // A must still be readable after submitting B
    };
    TEST_ASSERT_TRUE(bus.q.submit(a, request(1), resubmit, &chain));
    TEST_ASSERT_TRUE(bus.q.submit(b, request(2)));
    bus.start(1);
    bus.receive(response(101), 10);
    TEST_ASSERT_TRUE(chain.accepted);
    TEST_ASSERT_EQUAL(1, chain.first.calls);
    TEST_ASSERT_EQUAL(1, chain.first.reply.regAddress);
    TEST_ASSERT_EQUAL(101, chain.first.reply.data[0]);
    bus.start(2, 10);
    bus.receive(response(102), 20);
    Frame out;
    TEST_ASSERT_TRUE(bus.q.wait(b, 0, out) == Result::SUCCESS);
    TEST_ASSERT_EQUAL(102, out.data[0]);
    bus.start(3, 20);
    bus.receive(response(103), 30);
    TEST_ASSERT_EQUAL(1, chain.next.calls);
    TEST_ASSERT_EQUAL(103, chain.next.reply.data[0]);
}

void callback_only_times_out_on_bus() {
    Bus bus;
    LocalExchange a, b, c;
    Capture first, second, third;
    bus.q.submit(a, request(1), Capture::record, &first);
    bus.q.submit(b, request(2), Capture::record, &second);
    bus.q.submit(c, request(3), Capture::record, &third);
    bus.start(1);
    TEST_ASSERT_EQUAL(0, bus.q.poll(50, 100));
    TEST_ASSERT_TRUE(first.result == Result::ERR_TIMEOUT);
    TEST_ASSERT_EQUAL(NULL_MSG, first.reply.type);
    bus.start(2, 50);
    bus.receive(response(), 100); // deadline and RX coincide
    TEST_ASSERT_EQUAL(0, bus.q.poll(100, 100));
    TEST_ASSERT_TRUE(second.result == Result::ERR_TIMEOUT);
    TEST_ASSERT_EQUAL(0, third.calls);
    bus.start(3, 100);
    bus.receive(response(103), 149);
    bus.q.poll(200, 100);
    TEST_ASSERT_TRUE(third.result == Result::SUCCESS);
    TEST_ASSERT_EQUAL(1, first.calls);
    TEST_ASSERT_EQUAL(1, second.calls);
    TEST_ASSERT_EQUAL(1, third.calls);
}

void immediate_failures_yield_after_a_full_burst() {
    Bus bus;
    LocalExchange slot;
    Capture capture;
    RequestStatus revoked;
    delayedTicks = 0;
    for (unsigned i = 1; i <= 2 * ExchangeQueue::Capacity; ++i) {
        const bool cancel = i % 2;
        const auto token = cancel ? RequestToken{&revoked, 1} : RequestToken{};
        TEST_ASSERT_TRUE(bus.q.submit(slot, request(), Capture::record, &capture, token));
        if (cancel) TEST_ASSERT_FALSE(bus.q.prepareTx(bus.tx));
        else {
            TEST_ASSERT_TRUE(bus.q.prepareTx(bus.tx));
            bus.q.transmitted(false, 0, false);
        }
        TEST_ASSERT_EQUAL(cancel ? Result::CANCELLED : Result::ERR_TX_FAILED, capture.result);
        TEST_ASSERT_EQUAL(i, capture.calls);
        TEST_ASSERT_EQUAL(i / ExchangeQueue::Capacity, delayedTicks);
    }
}

void callback_terminal_paths_and_rejection() {
    Bus bus;
    LocalExchange slot;
    Capture capture;
    auto submit = [&](Frame f) { return bus.q.submit(slot, f, Capture::record, &capture); };
    TEST_ASSERT_TRUE(submit(request()));
    TEST_ASSERT_FALSE(submit(request(2)));
    TEST_ASSERT_TRUE(bus.q.prepareTx(bus.tx));
    bus.q.transmitted(false, 0, false);
    TEST_ASSERT_TRUE(capture.result == Result::ERR_TX_FAILED);
    TEST_ASSERT_EQUAL(NULL_MSG, capture.reply.type);
    submit(request());
    bus.start(7);
    auto wrong = response();
    wrong.regCount = 2;
    bus.receive(wrong, 10);
    TEST_ASSERT_TRUE(capture.result == Result::ERR_INVALID_RESPONSE);
    Frame write = request(4);
    write.fc = WRITE_REGISTER;
    write.slaveId = 0;
    submit(write);
    bus.start(4);
    TEST_ASSERT_TRUE(capture.result == Result::SUCCESS);
    TEST_ASSERT_EQUAL(RESPONSE, capture.reply.type);
    TEST_ASSERT_EQUAL(4, capture.reply.regAddress);
    auto read = request(1234);
    read.regCount = 3;
    TEST_ASSERT_TRUE(submit(read));
    bus.start(1234);
    Frame exception;
    exception.type = RESPONSE;
    exception.slaveId = read.slaveId;
    exception.fc = read.fc;
    exception.exceptionCode = ILLEGAL_DATA_ADDRESS;
    bus.receive(exception, 10);
    TEST_ASSERT_TRUE(capture.result == Result::SUCCESS);
    TEST_ASSERT_EQUAL(ILLEGAL_DATA_ADDRESS, capture.reply.exceptionCode);
    TEST_ASSERT_EQUAL(read.regAddress, capture.reply.regAddress);
    TEST_ASSERT_EQUAL(read.regCount, capture.reply.regCount);
    TEST_ASSERT_EQUAL(4, capture.calls);
}

void close_drops_waiting_and_active_callbacks() {
    Bus bus;
    Capture capture;
    {
        LocalExchange active, waiting;
        bus.q.submit(active, request(1), Capture::record, &capture);
        bus.q.submit(waiting, request(2), Capture::record, &capture);
        bus.start(1);
        bus.q.close(waiting);
        bus.q.close(active);
    }
    bus.receive(response(), 10);
    TEST_ASSERT_FALSE(bus.q.prepareTx(bus.tx));
    TEST_ASSERT_EQUAL(0, capture.calls);
}

// Only exercise the public interface contract. Tests drive the real queue
// directly and revoke upstream requests by ID, without running a transport.
struct Port : ModbusInterface::IInterface {
    explicit Port(Role role, bool extended = false) : IInterface(50) {
        _role = role;
        _extendedSlaveIds = extended;
        _catchAllSlaveIds = extended && role == SERVER;
    }
    struct Reply { Frame frame; uint32_t id; };
    std::vector<Reply> replies;
    std::map<uint32_t, RequestStatus> requests;
    std::function<void()> beforeSend, onSubmit;
    bool started = false;

    Result begin() override { started = true; return SUCCESS; }
    TaskHandle_t getRxTxTaskHandle() override { return started ? this : nullptr; }
    ExchangeQueue& queue() { return _exchanges; }
    void wakeExchange() override { if (onSubmit) onSubmit(); }
    void receive(const Frame& frame, uint32_t id) {
        requests[id].id = id;
        notifyCallbacks(frame, id);
    }
    RequestToken watchExchange(uint32_t id) override { return {&requests.at(id), id}; }
    void revoke(uint32_t id) { requests.at(id).revoke(id); }
    Result sendFrame(const Frame& frame, uint32_t id) override {
        if (beforeSend) beforeSend();
        replies.push_back({frame, id});
        return SUCCESS;
    }
};

struct Gateway {
    Port master{MASTER}, server{SERVER, true};
    Bridge bridge{server, master};
    uint8_t bytes[ModbusCodec::RTU::MAX_FRAME_SIZE];
    ByteBuffer tx{bytes, sizeof(bytes)};

    void start(uint16_t address, TickType_t now = 0) {
        TEST_ASSERT_TRUE(master.queue().prepareTx(tx));
        Frame decoded;
        TEST_ASSERT_EQUAL(ModbusCodec::SUCCESS, ModbusCodec::RTU::decode(tx, decoded, REQUEST));
        TEST_ASSERT_EQUAL(address, decoded.regAddress);
        master.queue().transmitted(true, now, false);
    }
    void reply(uint16_t value) {
        auto frame = response(value);
        master.queue().receive(frame, 1);
    }
};

void client_rejects_invalid_rtu_ids_and_quantities_before_admission() {
    Gateway g;
    Client client(g.master);
    Frame out;
    TEST_ASSERT_EQUAL(Result::ERR_NOT_INITIALIZED, client.sendRequest(request(), out));
    TEST_ASSERT_EQUAL(Client::SUCCESS, client.begin());
    uint16_t value = 42;
    for (uint8_t id : {248, 255}) {
        TEST_ASSERT_EQUAL(Client::ERR_INVALID_FRAME, client.write(id, HOLDING_REGISTER, 0, 1, &value));
        TEST_ASSERT_EQUAL(Client::ERR_INVALID_FRAME, client.read(id, HOLDING_REGISTER, 0, 1, &value));
    }
    TEST_ASSERT_EQUAL(Client::ERR_INVALID_FRAME, client.read(1, HOLDING_REGISTER, 0, MAX_REGISTERS_READ + 1, &value));
    TEST_ASSERT_EQUAL(Client::ERR_INVALID_FRAME, client.write(1, HOLDING_REGISTER, 0, MAX_REGISTERS_WRITE + 1, &value));
    TEST_ASSERT_EQUAL(100, g.master.queue().poll(0, 100));
}

void validate_coil_before_admission() {
    Gateway g;
    TEST_ASSERT_EQUAL(Modbus::Bridge::SUCCESS, g.bridge.begin());
    Client local(g.master);
    TEST_ASSERT_EQUAL(Client::SUCCESS, local.begin());
    Capture capture;
    auto coil = request(10);
    coil.fc = WRITE_COIL;
    coil.data[0] = 0xff00;
    TEST_ASSERT_TRUE(local.sendRequest(coil, Capture::record, &capture) == Result::ERR_INVALID_FRAME);
    TEST_ASSERT_FALSE(g.master.queue().prepareTx(g.tx));
    TEST_ASSERT_EQUAL(0, capture.calls);
}

void write_echo_must_match_the_actual_request() {
    Gateway g;
    TEST_ASSERT_EQUAL(Modbus::Bridge::SUCCESS, g.bridge.begin());
    Client local(g.master);
    TEST_ASSERT_EQUAL(Client::SUCCESS, local.begin());
    for (auto fc : {WRITE_REGISTER, WRITE_COIL, WRITE_MULTIPLE_REGISTERS, WRITE_MULTIPLE_COILS}) {
        Frame write = request(10);
        write.fc = fc;
        const bool single = fc == WRITE_REGISTER || fc == WRITE_COIL;
        write.regCount = single ? 1 : 5;
        write.data[0] = 1;
        Capture capture;
        for (int i = 0; i < 3; ++i) {
            TEST_ASSERT_TRUE(local.sendRequest(write, Capture::record, &capture) == Result::SUCCESS);
            g.start(10);
            Frame ack = write;
            ack.type = RESPONSE;
            if (i == 0) ++ack.regAddress;
            if (i == 1) {
                if (single) ack.data[0] = 0;
                else ack.regCount = 3;
            }
            g.master.queue().receive(ack, 1);
            TEST_ASSERT_EQUAL(i + 1, capture.calls);
            TEST_ASSERT_TRUE(capture.result == (i == 2 ? Result::SUCCESS : Result::ERR_INVALID_RESPONSE));
        }
    }
    Frame write = request(100);
    write.fc = WRITE_MULTIPLE_REGISTERS;
    write.regCount = 5;
    g.server.receive(write, 71);
    g.start(100);
    Frame ack = write;
    ack.type = RESPONSE;
    ack.regCount = 3;
    g.master.queue().receive(ack, 1);
    TEST_ASSERT_EQUAL(1, g.server.replies.size());
    TEST_ASSERT_EQUAL(GATEWAY_TARGET_DEVICE_FAILED_TO_RESPOND, g.server.replies[0].frame.exceptionCode);
}

void bridge_skips_an_already_revoked_request() {
    Gateway g;
    TEST_ASSERT_EQUAL(Bridge::SUCCESS, g.bridge.begin());
    Frame write = request(10);
    write.fc = WRITE_REGISTER;
    g.server.requests[1].id = 0;
    g.server.notifyCallbacks(write, 1);
    TEST_ASSERT_FALSE(g.master.queue().prepareTx(g.tx));
    TEST_ASSERT_TRUE(g.server.replies.empty());
}

void bridge_cancelled_write_advances_fifo() {
    Gateway g;
    TEST_ASSERT_EQUAL(Modbus::Bridge::SUCCESS, g.bridge.begin());
    Client local(g.master);
    TEST_ASSERT_EQUAL(Client::SUCCESS, local.begin());
    Capture localRead;
    TEST_ASSERT_TRUE(local.sendRequest(request(1), Capture::record, &localRead) == Result::SUCCESS);
    g.start(1);
    auto write = request(10);
    write.fc = WRITE_REGISTER;
    g.server.receive(write, 71);
    g.server.revoke(71);
    g.server.receive(request(11), 72);
    g.reply(101);
    TEST_ASSERT_EQUAL(1, localRead.calls);
    // The next request reclaimed the revoked slot before the bus became free.
    TEST_ASSERT_TRUE(g.server.replies.empty());
    g.start(11);
    g.reply(111);
    TEST_ASSERT_EQUAL(1, g.server.replies.size());
    TEST_ASSERT_EQUAL(72, g.server.replies[0].id);
    TEST_ASSERT_EQUAL(111, g.server.replies[0].frame.data[0]);
}

void new_client_at_same_address_does_not_inherit_a_turn() {
    Gateway g;
    std::optional<Client> first;
    Client other(g.master);
    Capture initial, next, waiting;
    TEST_ASSERT_EQUAL(Client::SUCCESS, other.begin());
    TEST_ASSERT_EQUAL(Client::SUCCESS, first.emplace(g.master).begin());
    TEST_ASSERT_EQUAL(Client::SUCCESS, first->sendRequest(request(1), Capture::record, &initial));
    g.start(1);
    g.reply(101);
    TEST_ASSERT_EQUAL(1, initial.calls);

    // Reconstruct in the same storage, as happens with successive stack frames.
    TEST_ASSERT_EQUAL(Client::SUCCESS, first.emplace(g.master).begin());
    TEST_ASSERT_EQUAL(Client::SUCCESS, first->sendRequest(request(2), Capture::record, &next));
    TEST_ASSERT_EQUAL(Client::SUCCESS, other.sendRequest(request(3), Capture::record, &waiting));
    g.start(2);
    g.reply(102);
    g.start(3);
    g.reply(103);
    TEST_ASSERT_EQUAL(1, next.calls);
    TEST_ASSERT_EQUAL(1, waiting.calls);
}

void bridge_gives_way_to_client_and_skips_closed_waiter() {
    Gateway g;
    TEST_ASSERT_EQUAL(Modbus::Bridge::SUCCESS, g.bridge.begin());
    g.server.receive(request(1), 81);
    g.start(1);
    g.server.receive(request(2), 82);
    g.server.receive(request(3), 83);
    g.server.receive(request(4), 84);
    g.server.revoke(82); // Waiting in the shared FIFO
    g.server.revoke(81); // Committed in RTU
    Client local(g.master);
    TEST_ASSERT_EQUAL(Client::SUCCESS, local.begin());
    Capture localRead;
    TEST_ASSERT_TRUE(local.sendRequest(request(9), Capture::record, &localRead) == Result::SUCCESS);
    g.reply(101);
    TEST_ASSERT_TRUE(g.server.replies.empty());
    g.start(9); // Submitted last, but the Bridge had the previous turn
    g.reply(109);
    TEST_ASSERT_EQUAL(1, localRead.calls);
    TEST_ASSERT_EQUAL(109, localRead.reply.data[0]);
    TEST_ASSERT_FALSE(g.master.queue().prepareTx(g.tx)); // Cancelled 2
    TEST_ASSERT_TRUE(g.tx.empty());
    g.start(3);
    g.reply(103);
    g.start(4);
    g.reply(104);
    TEST_ASSERT_EQUAL(2, g.server.replies.size());
    TEST_ASSERT_EQUAL(83, g.server.replies[0].id);
    TEST_ASSERT_EQUAL(84, g.server.replies[1].id);
}

void dropped_request_does_not_use_up_a_turn() {
    Gateway g;
    TEST_ASSERT_EQUAL(Modbus::Bridge::SUCCESS, g.bridge.begin());
    Client local(g.master);
    TEST_ASSERT_EQUAL(Client::SUCCESS, local.begin());
    Capture read;
    TEST_ASSERT_TRUE(local.sendRequest(request(9), Capture::record, &read) == Result::SUCCESS);
    g.start(9);
    g.server.receive(request(1), 81);
    g.server.receive(request(2), 82);
    g.server.revoke(81);
    g.reply(109);
    TEST_ASSERT_TRUE(local.sendRequest(request(10), Capture::record, &read) == Result::SUCCESS);
    TEST_ASSERT_FALSE(g.master.queue().prepareTx(g.tx)); // Cancelled 1
    g.start(2); // Still the Bridge's turn
    g.reply(102);
    g.start(10);
    g.reply(110);
    TEST_ASSERT_EQUAL(2, read.calls);
    TEST_ASSERT_EQUAL(1, g.server.replies.size());
}

void every_requester_gets_its_turn() {
    // Two Clients resubmit from their callback while the Bridge always has requests waiting.
    Gateway g;
    TEST_ASSERT_EQUAL(Modbus::Bridge::SUCCESS, g.bridge.begin());
    struct Poller {
        Client client;
        uint16_t address;
        unsigned done = 0;
        Poller(ModbusInterface::IInterface& bus, uint16_t a) : client(bus), address(a) {}
        bool submit() {
            return client.sendRequest(request(address), [](Result result, const Frame*, void* ctx) {
                auto& self = *static_cast<Poller*>(ctx);
                if (result != Result::SUCCESS) return;
                ++self.done;
                self.submit();
            }, this) == Result::SUCCESS;
        }
    } a(g.master, 11), b(g.master, 12);
    TEST_ASSERT_EQUAL(Client::SUCCESS, a.client.begin());
    TEST_ASSERT_EQUAL(Client::SUCCESS, b.client.begin());
    uint32_t id = 1;
    for (; id <= 3; ++id) g.server.receive(request(20), id);
    TEST_ASSERT_TRUE(a.submit());
    TEST_ASSERT_TRUE(b.submit());
    for (unsigned round = 0; round < 10; ++round, ++id) {
        g.start(20);
        g.server.receive(request(20), id); // Never out of work
        g.reply(1);
        g.start(11);
        g.reply(2);
        g.start(12);
        g.reply(3);
    }
    TEST_ASSERT_EQUAL(10, a.done);
    TEST_ASSERT_EQUAL(10, b.done);
    TEST_ASSERT_EQUAL(10, g.server.replies.size());
}

void clients_arriving_during_a_bridge_turn_all_pass_before_its_next_one() {
    // The Bridge has more requests waiting when both Clients submit.
    Gateway g;
    TEST_ASSERT_EQUAL(Modbus::Bridge::SUCCESS, g.bridge.begin());
    Client a(g.master), b(g.master);
    TEST_ASSERT_EQUAL(Client::SUCCESS, a.begin());
    TEST_ASSERT_EQUAL(Client::SUCCESS, b.begin());
    for (uint32_t id = 1; id <= 3; ++id) g.server.receive(request(20 + id), id);
    g.start(21);
    Capture readA, readB;
    TEST_ASSERT_TRUE(a.sendRequest(request(11), Capture::record, &readA) == Result::SUCCESS);
    TEST_ASSERT_TRUE(b.sendRequest(request(12), Capture::record, &readB) == Result::SUCCESS);
    g.reply(1);
    g.start(11);
    g.reply(2);
    g.start(12); // Not another Bridge request first
    g.reply(3);
    g.start(22);
    g.reply(4);
    g.start(23);
    g.reply(5);
    TEST_ASSERT_EQUAL(1, readA.calls);
    TEST_ASSERT_EQUAL(1, readB.calls);
    TEST_ASSERT_EQUAL(3, g.server.replies.size());
}

void silent_device_polled_upstream_does_not_starve_client() {
    // Four upstream connections ask again as soon as they get their timeout. The
    // local Client's own device answers: it waits for one upstream timeout at most.
    Gateway g; // Response deadline: 50 ticks
    TEST_ASSERT_EQUAL(Modbus::Bridge::SUCCESS, g.bridge.begin());
    Client local(g.master);
    TEST_ASSERT_EQUAL(Client::SUCCESS, local.begin());
    uint32_t id = 1;
    for (; id <= 4; ++id) g.server.receive(request(20), id);
    TickType_t now = 0;
    for (unsigned round = 1; round <= 10; ++round, ++id) {
        g.start(20, now);
        Capture read;
        TEST_ASSERT_TRUE(local.sendRequest(request(9), Capture::record, &read) == Result::SUCCESS);
        now += 50;
        g.master.queue().poll(now, 100); // Silent device
        TEST_ASSERT_EQUAL(round, g.server.replies.size());
        TEST_ASSERT_EQUAL(GATEWAY_TARGET_DEVICE_FAILED_TO_RESPOND, g.server.replies.back().frame.exceptionCode);
        g.server.receive(request(20), id);
        g.start(9, now);
        auto frame = response(109);
        g.master.queue().receive(frame, now + 1);
        TEST_ASSERT_TRUE(read.result == Result::SUCCESS);
    }
}

void zero_is_never_translated_between_tcp_and_rtu() {
    Gateway g;
    TEST_ASSERT_EQUAL(Bridge::SUCCESS, g.bridge.begin());
    Frame f = request(7);
    f.slaveId = 0;
    for (auto fc : {READ_HOLDING_REGISTERS, WRITE_REGISTER}) {
        f.fc = fc;
        g.server.receive(f, 1);
        TEST_ASSERT_FALSE(g.master.queue().prepareTx(g.tx));
        TEST_ASSERT_EQUAL(GATEWAY_PATH_UNAVAILABLE, g.server.replies.back().frame.exceptionCode);
    }
    TEST_ASSERT_EQUAL(2, g.server.replies.size());

    Port serial(SERVER), master(MASTER, true);
    Bridge reverse(serial, master);
    TEST_ASSERT_EQUAL(Bridge::SUCCESS, reverse.begin());
    serial.notifyCallbacks(f, 0);
    TEST_ASSERT_EQUAL(100, master.queue().poll(0, 100));

    Port source(SERVER);
    Bridge serialOnly(source, g.master);
    TEST_ASSERT_EQUAL(Bridge::SUCCESS, serialOnly.begin());
    source.notifyCallbacks(f, 0);
    g.start(7);
    TEST_ASSERT_FALSE(g.master.queue().waitingForReply());
    TEST_ASSERT_TRUE(source.replies.empty());

    // Rejection also stays silent, even before the RTU codec sees a reply.
    f.exceptionCode = ILLEGAL_DATA_VALUE;
    source.notifyCallbacks(f, 0);
    TEST_ASSERT_FALSE(g.master.queue().prepareTx(g.tx));
    TEST_ASSERT_TRUE(source.replies.empty());
}

void bridge_timeout_and_failure() {
    Gateway g;
    TEST_ASSERT_EQUAL(Bridge::SUCCESS, g.bridge.begin());
    g.server.receive(request(8), 2);
    g.server.receive(request(9), 3);
    g.start(8);
    TEST_ASSERT_EQUAL(0, g.master.queue().poll(50, 100));
    TEST_ASSERT_TRUE(g.master.queue().prepareTx(g.tx));
    g.master.queue().transmitted(false, 51, false);
    TEST_ASSERT_EQUAL(2, g.server.replies.size());
    TEST_ASSERT_EQUAL(2, g.server.replies[0].id);
    TEST_ASSERT_EQUAL(GATEWAY_TARGET_DEVICE_FAILED_TO_RESPOND, g.server.replies[0].frame.exceptionCode);
    TEST_ASSERT_EQUAL(3, g.server.replies[1].id);
    TEST_ASSERT_EQUAL(GATEWAY_PATH_UNAVAILABLE, g.server.replies[1].frame.exceptionCode);
}

void bridge_full_queue_reclaims_closed_request_in_order() {
    Gateway g;
    TEST_ASSERT_EQUAL(Modbus::Bridge::SUCCESS, g.bridge.begin());
    g.server.receive(request(1), 1);
    g.start(1);
    for (unsigned i = 2; i <= 5; ++i) g.server.receive(request(i), i);
    g.server.receive(request(6), 6); // Pool full including the active request
    TEST_ASSERT_EQUAL(1, g.server.replies.size());
    TEST_ASSERT_EQUAL(6, g.server.replies[0].id);
    TEST_ASSERT_EQUAL(SLAVE_DEVICE_BUSY, g.server.replies[0].frame.exceptionCode);
    g.server.revoke(3);
    g.server.receive(request(8), 8);
    g.reply(101);
    for (unsigned i : {2, 4, 5}) {
        g.start(i);
        g.reply(100 + i);
    }
    g.start(8);
    g.reply(108);
    TEST_ASSERT_EQUAL(6, g.server.replies.size());
    TEST_ASSERT_EQUAL(1, g.server.replies[1].id);
    TEST_ASSERT_EQUAL(8, g.server.replies.back().id);
}

void bridge_rejected_request_does_not_stall_successor() {
    Gateway g;
    TEST_ASSERT_EQUAL(Modbus::Bridge::SUCCESS, g.bridge.begin());
    g.server.receive(request(1), 1);
    g.start(1);
    auto invalid = request(2);
    invalid.slaveId = 250; // TCP unit ID outside the RTU range
    g.server.receive(invalid, 2);
    g.server.receive(request(3), 3);
    g.reply(101);
    g.start(3);
    g.reply(103);
    TEST_ASSERT_EQUAL(3, g.server.replies.size());
    TEST_ASSERT_EQUAL(2, g.server.replies[0].id); // Immediate rejection while 1 is active
    TEST_ASSERT_EQUAL(GATEWAY_PATH_UNAVAILABLE, g.server.replies[0].frame.exceptionCode);
    TEST_ASSERT_EQUAL(1, g.server.replies[1].id);
    TEST_ASSERT_EQUAL(3, g.server.replies[2].id);
}

void bridge_admitted_write_survives_master_saturation() {
    Gateway g;
    TEST_ASSERT_EQUAL(Modbus::Bridge::SUCCESS, g.bridge.begin());
    g.server.receive(request(1), 1);
    g.start(1);
    g.server.receive(request(2), 2);
    Frame write = request(3);
    write.fc = WRITE_REGISTER;
    g.server.receive(write, 3);
    LocalExchange locals[ExchangeQueue::Capacity - 2];
    unsigned address = 10;
    for (auto& local : locals) TEST_ASSERT_TRUE(g.master.queue().submit(local, request(address++)));
    g.server.receive(request(4), 4);
    TEST_ASSERT_EQUAL(1, g.server.replies.size());
    TEST_ASSERT_EQUAL(4, g.server.replies[0].id);
    TEST_ASSERT_EQUAL(SLAVE_DEVICE_BUSY, g.server.replies[0].frame.exceptionCode);
    g.reply(101);
    for (unsigned i = 10; i < address; ++i) { // The Bridge had the previous turn
        g.start(i);
        g.reply(i);
    }
    g.start(2);
    g.reply(102);
    g.start(3);
    write.type = RESPONSE;
    g.master.queue().receive(write, 1);
    TEST_ASSERT_EQUAL(4, g.server.replies.size());
    TEST_ASSERT_EQUAL(3, g.server.replies.back().id);
    TEST_ASSERT_EQUAL(1, g.server.replies[1].id);
    TEST_ASSERT_EQUAL(2, g.server.replies[2].id);
}

void bridge_reclaims_active_slot_but_old_reply_cannot_reach_new_connection() {
    Gateway g;
    TEST_ASSERT_EQUAL(Modbus::Bridge::SUCCESS, g.bridge.begin());
    g.server.receive(request(1), 1);
    g.start(1);
    g.server.revoke(1);
    for (unsigned i = 2; i <= 5; ++i) g.server.receive(request(i), i);
    TEST_ASSERT_FALSE(g.master.queue().prepareTx(g.tx));
    g.reply(111);
    TEST_ASSERT_TRUE(g.server.replies.empty());
    for (unsigned i = 2; i <= 5; ++i) {
        g.start(i);
        g.reply(100 + i);
        TEST_ASSERT_EQUAL(i - 1, g.server.replies.size());
        TEST_ASSERT_EQUAL(i, g.server.replies.back().id);
        TEST_ASSERT_EQUAL(100 + i, g.server.replies.back().frame.data[0]);
    }
}

void bridge_does_not_recycle_a_relay_during_delivery() {
    Gateway g;
    TEST_ASSERT_EQUAL(Modbus::Bridge::SUCCESS, g.bridge.begin());
    g.server.receive(request(1), 1);
    g.start(1);
    g.server.beforeSend = [&] {
        // Submit while the first reply still borrows its relay.
        if (!g.server.requests.at(1).id.load()) return;
        g.server.revoke(1);
        g.server.receive(request(42), 9);
        for (unsigned i = 2; i <= 5; ++i) g.server.receive(request(i), i);
    };
    g.reply(101);
    g.server.beforeSend = {};
    TEST_ASSERT_EQUAL(2, g.server.replies.size());
    TEST_ASSERT_EQUAL(5, g.server.replies[0].id);
    TEST_ASSERT_EQUAL(SLAVE_DEVICE_BUSY, g.server.replies[0].frame.exceptionCode);
    TEST_ASSERT_EQUAL(1, g.server.replies[1].id);
    g.start(42);
    g.reply(142);
    for (unsigned i = 2; i <= 4; ++i) {
        g.start(i);
        g.reply(100 + i);
        TEST_ASSERT_EQUAL(i, g.server.replies.back().id);
    }
}

void tcp_responder_is_exclusive_but_observers_can_stay() {
    Gateway g;
    unsigned seen = 0;
    TEST_ASSERT_EQUAL(ModbusInterface::IInterface::SUCCESS,
        g.server.setRcvCallback([](const Frame&, uint32_t, void* ctx) {
            ++*static_cast<unsigned*>(ctx);
        }, &seen));
    {
        Port otherMaster(MASTER);
        Bridge first(g.server, otherMaster);
        TEST_ASSERT_EQUAL(Bridge::SUCCESS, first.begin());
        TEST_ASSERT_EQUAL(Bridge::ERR_INIT_FAILED, g.bridge.begin());
        TEST_ASSERT_FALSE(g.master.started);
        g.server.receive(request(1), 1);
        TEST_ASSERT_EQUAL(1, seen);
        g.server.removeRcvCallbacks(&seen);
        TEST_ASSERT_EQUAL(Bridge::ERR_INIT_FAILED, g.bridge.begin());
    }
    TEST_ASSERT_EQUAL(Bridge::SUCCESS, g.bridge.begin());
}

void bridge_reserves_before_start_and_releases_on_failure() {
    struct Endpoint : Port {
        explicit Endpoint(Role role) : Port(role, true) {}
        bool fail = false;
        Result begin() override {
            if (_role == SERVER) {
                receive(request(7), 42);
                auto zero = request(8);
                zero.slaveId = 0;
                receive(zero, 43);
            }
            return fail ? ERR_INIT_FAILED : Port::begin();
        }
    };
    Endpoint server(SERVER), master(MASTER);
    Bridge bridge(server, master);

    master.fail = true;
    TEST_ASSERT_EQUAL(Bridge::ERR_INIT_FAILED, bridge.begin());
    TEST_ASSERT_TRUE(server.replies.empty());
    master.fail = false;
    server.fail = true;
    TEST_ASSERT_EQUAL(Bridge::ERR_INIT_FAILED, bridge.begin());
    TEST_ASSERT_EQUAL(2, server.replies.size());
    TEST_ASSERT_EQUAL(43, server.replies[1].id);
    TEST_ASSERT_EQUAL(42, server.replies[0].id);
    TEST_ASSERT_EQUAL(SLAVE_DEVICE_BUSY, server.replies[0].frame.exceptionCode);
    server.fail = false;
    TEST_ASSERT_EQUAL(Bridge::SUCCESS, bridge.begin());
    TEST_ASSERT_EQUAL(Bridge::SUCCESS, bridge.begin());
    TEST_ASSERT_EQUAL(4, server.replies.size());
    TEST_ASSERT_EQUAL(SLAVE_DEVICE_BUSY, server.replies[3].frame.exceptionCode);
    TEST_ASSERT_EQUAL(100, master.queue().poll(0, 100));
    server.receive(request(9), 44);
    TEST_ASSERT_EQUAL(0, master.queue().poll(0, 100));
}

void bridge_teardown_drops_queued_work() {
    Port master(MASTER), server(SERVER, true);
    {
        Bridge bridge(server, master);
        TEST_ASSERT_EQUAL(Bridge::SUCCESS, bridge.begin());
        server.receive(request(1), 1);
        server.receive(request(2), 2);
    }
    TEST_ASSERT_EQUAL(ModbusInterface::IInterface::ERR_NO_CALLBACKS, server.notifyCallbacks(request(), 2));
    TEST_ASSERT_EQUAL(100, master.queue().poll(1, 100));
    TEST_ASSERT_TRUE(server.replies.empty());
}

void revoked_while_connecting() {
    Bus bus;
    RequestStatus status;
    status.id = 42;
    Exchange relay;
    Result result = Result::PENDING;
    auto complete = [](Result value, const Frame*, void* ctx) { *static_cast<Result*>(ctx) = value; };
    TEST_ASSERT_TRUE(bus.q.submit(relay, request(), complete, &result, {&status, 42}));
    TEST_ASSERT_TRUE(bus.q.prepareTx(bus.tx));
    status.revoke(42);
    TEST_ASSERT_FALSE(bus.q.commitSend());
    bus.q.transmitted(false, 0, false);
    TEST_ASSERT_TRUE(result == Result::CANCELLED);
    TEST_ASSERT_FALSE(bus.q.waitingForReply());
    TEST_ASSERT_TRUE(bus.q.submit(relay, request(), complete, &result));
    bus.q.close(relay);
}

void bridge_rechecks_revocation_before_send_and_preserves_unit_zero() {
    Port server(SERVER, true), master(MASTER, true);
    Bridge bridge(server, master);
    TEST_ASSERT_EQUAL(Bridge::SUCCESS, bridge.begin());
    Frame write = request(11);
    write.fc = WRITE_REGISTER;
    write.slaveId = 0;
    auto& q = master.queue();
    uint8_t bytes[ModbusCodec::TCP::MAX_FRAME_SIZE];
    ByteBuffer tx(bytes, sizeof(bytes));
    auto encode = [](const Frame& f, ByteBuffer& b) { return ModbusCodec::TCP::encode(f, b, 1); };
    server.receive(write, 1);
    TEST_ASSERT_TRUE(q.prepareTx(tx, encode));
    server.revoke(1);
    server.receive(write, 2); // Reuse the relay before the old send commits.
    TEST_ASSERT_FALSE(q.commitSend());
    q.transmitted(false, 0, true);
    TEST_ASSERT_TRUE(server.replies.empty());
    tx.clear();
    TEST_ASSERT_TRUE(q.prepareTx(tx, encode));
    TEST_ASSERT_TRUE(q.commitSend());
    q.transmitted(true, 0, true);
    TEST_ASSERT_TRUE(q.waitingForReply());
    write.type = RESPONSE;
    write.exceptionCode = ILLEGAL_DATA_ADDRESS;
    q.receive(write, 1);
    TEST_ASSERT_EQUAL(1, server.replies.size());
    TEST_ASSERT_EQUAL(2, server.replies[0].id);
    TEST_ASSERT_EQUAL(ILLEGAL_DATA_ADDRESS, server.replies[0].frame.exceptionCode);
}

void uart_timing_tracks_format_and_baud() {
    using namespace ModbusHAL::timing;
    TEST_ASSERT_EQUAL(4011, silenceUs(9600));
    TEST_ASSERT_EQUAL(2006, silenceUs(19200));
    TEST_ASSERT_EQUAL(1750, silenceUs(19201));
    TEST_ASSERT_EQUAL(7, rxSymbols(silenceUs(38400), 38400, 10, 1023));
    TEST_ASSERT_EQUAL(21, rxSymbols(silenceUs(115200), 115200, 10, 1023));
    TEST_ASSERT_EQUAL(93, rxSymbols(9000, 115200, 11, 1023));
    TEST_ASSERT_EQUAL(85, rxSymbols(UINT64_MAX, 115200, 12, 1023));
    TEST_ASSERT_EQUAL(84, rxSymbols(UINT64_MAX, 115200, 12, 1016));
    TEST_ASSERT_EQUAL(2225, drainMs(255, 1200, 10));
    TEST_ASSERT_EQUAL(1375, drainMs(255, 2400, 12));
}

void helpers_distinguish_exceptions_from_transport_errors() {
    Gateway g;
    Client client(g.master);
    TEST_ASSERT_EQUAL(Client::SUCCESS, client.begin());
    uint16_t value = 1234;
    ExceptionCode detail = SLAVE_DEVICE_BUSY;
    g.master.onSubmit = [&] {
        Frame reply;
        auto& q = g.master.queue();
        TEST_ASSERT_TRUE(q.prepareTx(g.tx));
        TEST_ASSERT_EQUAL(ModbusCodec::SUCCESS, ModbusCodec::RTU::decode(g.tx, reply, REQUEST));
        q.transmitted(true, 0, false);
        reply.type = RESPONSE;
        reply.exceptionCode = ILLEGAL_DATA_ADDRESS;
        q.receive(reply, 1);
    };
    for (bool write : {false, true}) {
        for (bool withDetail : {false, true}) {
            auto* out = withDetail ? &detail : nullptr;
            const auto result = write ? client.write(1, HOLDING_REGISTER, 12, 1, &value, out)
                                      : client.read(1, HOLDING_REGISTER, 12, 1, &value, out);
            TEST_ASSERT_EQUAL(Client::ERR_EXCEPTION, result);
            if (out) TEST_ASSERT_EQUAL(ILLEGAL_DATA_ADDRESS, detail);
            TEST_ASSERT_EQUAL(1234, value);
        }
    }
    Frame reply;
    TEST_ASSERT_EQUAL(Client::SUCCESS, client.sendRequest(request(), reply));
    TEST_ASSERT_EQUAL(ILLEGAL_DATA_ADDRESS, reply.exceptionCode);
    TEST_ASSERT_EQUAL(Client::ERR_INVALID_FRAME, client.read(1, HOLDING_REGISTER, 0, 0, &value, &detail));
    TEST_ASSERT_EQUAL(NULL_EXCEPTION, detail);
    detail = ILLEGAL_DATA_VALUE;
    TEST_ASSERT_EQUAL(Client::ERR_INVALID_FRAME, client.write(1, INPUT_REGISTER, 0, 1, &value, &detail));
    TEST_ASSERT_EQUAL(NULL_EXCEPTION, detail);
    detail = ILLEGAL_DATA_VALUE;
    g.master.onSubmit = {};
    Client impatient(g.master, 1);
    TEST_ASSERT_EQUAL(Client::SUCCESS, impatient.begin());
    TEST_ASSERT_EQUAL(Client::ERR_WAIT_TIMEOUT, impatient.read(1, HOLDING_REGISTER, 12, 1, &value, &detail));
    TEST_ASSERT_EQUAL(NULL_EXCEPTION, detail);
    TEST_ASSERT_EQUAL(1234, value);
}

void typed_client_uses_the_same_fifo() {
    Gateway g;
    Client local(g.master);
    TEST_ASSERT_EQUAL(Client::SUCCESS, local.begin());
    bool bit = true;
    ExceptionCode detail = ILLEGAL_DATA_ADDRESS;
    TEST_ASSERT_EQUAL(Client::ERR_INVALID_FRAME, local.read(1, HOLDING_REGISTER, 0, 1, &bit, &detail));
    TEST_ASSERT_EQUAL(NULL_EXCEPTION, detail);
    TEST_ASSERT_TRUE(bit);
    TEST_ASSERT_EQUAL(Client::ERR_INVALID_FRAME, local.write(1, HOLDING_REGISTER, 0, 1, &bit));
    TEST_ASSERT_EQUAL(100, g.master.queue().poll(0, 100));
    uint16_t value = 0;
    g.master.onSubmit = [&] { g.start(12); g.reply(500); };
    TEST_ASSERT_EQUAL(Client::SUCCESS, local.read(1, HOLDING_REGISTER, 12, 1, &value));
    TEST_ASSERT_EQUAL(500, value);
    uint16_t input = 0xffff;
    g.master.onSubmit = [&] {
        auto& q = g.master.queue();
        TEST_ASSERT_TRUE(q.prepareTx(g.tx));
        Frame echo;
        TEST_ASSERT_EQUAL(ModbusCodec::SUCCESS, ModbusCodec::RTU::decode(g.tx, echo, REQUEST));
        TEST_ASSERT_EQUAL(1, echo.data[0]);
        TEST_ASSERT_EQUAL(13, echo.regAddress);
        q.transmitted(true, 0, false);
        echo.type = RESPONSE;
        q.receive(echo, 1);
    };
    TEST_ASSERT_EQUAL(Client::SUCCESS, local.write(1, COIL, 13, 1, &input));
}
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(disconnect_and_transaction_expiry_revoke_only_their_request);
    RUN_TEST(fifo_and_unread_completion);
    RUN_TEST(cancelled_write_never_reaches_wire);
    RUN_TEST(destroy_during_tx);
    RUN_TEST(reuse_while_old_reply_pending);
    RUN_TEST(published_response_survives_zero_wait);
    RUN_TEST(independent_transport_timeout_and_wrap);
    RUN_TEST(full_then_remove_middle);
    RUN_TEST(broadcast_acknowledges_tx_without_echoing_payload);
    RUN_TEST(terminal_paths);
    RUN_TEST(wake_signals_coalesce_until_consumed);
    RUN_TEST(abandoned_write_never_reaches_transport_and_next_runs);
    RUN_TEST(cancellation_after_commit_keeps_bus_until_reply);
    RUN_TEST(callback_resubmits_behind_waiter_and_keeps_reply);
    RUN_TEST(callback_only_times_out_on_bus);
    RUN_TEST(immediate_failures_yield_after_a_full_burst);
    RUN_TEST(callback_terminal_paths_and_rejection);
    RUN_TEST(close_drops_waiting_and_active_callbacks);
    RUN_TEST(client_rejects_invalid_rtu_ids_and_quantities_before_admission);
    RUN_TEST(validate_coil_before_admission);
    RUN_TEST(write_echo_must_match_the_actual_request);
    RUN_TEST(bridge_skips_an_already_revoked_request);
    RUN_TEST(bridge_cancelled_write_advances_fifo);
    RUN_TEST(new_client_at_same_address_does_not_inherit_a_turn);
    RUN_TEST(bridge_gives_way_to_client_and_skips_closed_waiter);
    RUN_TEST(dropped_request_does_not_use_up_a_turn);
    RUN_TEST(every_requester_gets_its_turn);
    RUN_TEST(clients_arriving_during_a_bridge_turn_all_pass_before_its_next_one);
    RUN_TEST(silent_device_polled_upstream_does_not_starve_client);
    RUN_TEST(zero_is_never_translated_between_tcp_and_rtu);
    RUN_TEST(bridge_timeout_and_failure);
    RUN_TEST(bridge_full_queue_reclaims_closed_request_in_order);
    RUN_TEST(bridge_rejected_request_does_not_stall_successor);
    RUN_TEST(bridge_admitted_write_survives_master_saturation);
    RUN_TEST(bridge_reclaims_active_slot_but_old_reply_cannot_reach_new_connection);
    RUN_TEST(bridge_does_not_recycle_a_relay_during_delivery);
    RUN_TEST(tcp_responder_is_exclusive_but_observers_can_stay);
    RUN_TEST(bridge_reserves_before_start_and_releases_on_failure);
    RUN_TEST(bridge_teardown_drops_queued_work);
    RUN_TEST(revoked_while_connecting);
    RUN_TEST(bridge_rechecks_revocation_before_send_and_preserves_unit_zero);
    RUN_TEST(uart_timing_tracks_format_and_baud);
    RUN_TEST(helpers_distinguish_exceptions_from_transport_errors);
    RUN_TEST(typed_client_uses_the_same_fifo);
    return UNITY_END();
}
