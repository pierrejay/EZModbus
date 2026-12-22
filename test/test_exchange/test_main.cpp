#include <unity.h>
#include <thread>
#include <memory>
#include "host.hpp"
#include "core/ModbusExchange.hpp"

using namespace Modbus;
using Result = Exchange::Result;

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
        q.transmitted(true, now);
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
    bus.q.transmitted(true, 10);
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

void terminal_paths() {
    Bus bus;
    LocalExchange slot;
    Frame out;
    TEST_ASSERT_TRUE(bus.q.submit(slot, Frame{}));
    TEST_ASSERT_FALSE(bus.q.prepareTx(bus.tx));
    TEST_ASSERT_TRUE(bus.q.wait(slot, 0, out) == Result::ERR_INVALID_FRAME);
    TEST_ASSERT_TRUE(bus.q.submit(slot, request()));
    TEST_ASSERT_TRUE(bus.q.prepareTx(bus.tx));
    bus.q.transmitted(false, 0);
    TEST_ASSERT_TRUE(bus.q.wait(slot, 0, out) == Result::ERR_TX_FAILED);
    Frame write = request();
    write.slaveId = 0;
    write.fc = WRITE_REGISTER;
    TEST_ASSERT_TRUE(bus.q.submit(slot, write));
    bus.start(7);
    TEST_ASSERT_TRUE(bus.q.wait(slot, 0, out) == Result::SUCCESS);
    TEST_ASSERT_EQUAL(RESPONSE, out.type);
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
    bus.q.transmitted(false, 0);
    TEST_ASSERT_TRUE(result == Result::CANCELLED);
    TEST_ASSERT_FALSE(bus.q.waitingForReply());
    TEST_ASSERT_TRUE(bus.q.available(relay));
}

void waiter_and_publisher_race() {
    Bus bus;
    for (unsigned i = 0; i < 200; ++i) {
        std::thread publisher;
        {
            LocalExchange slot;
            TEST_ASSERT_TRUE(bus.q.submit(slot, request()));
            bus.start(7);
            publisher = std::thread([&] { bus.receive(response(), 1); });
            Frame out;
            auto result = bus.q.wait(slot, i % 2 ? 0 : 1000, out);
            if (result != Result::SUCCESS && !(i % 2 && result == Result::ERR_WAIT_TIMEOUT)) std::abort();
            if (result == Result::SUCCESS && out.data[0] != 42) std::abort();
        } // Intentionally destroy before joining the publisher.
        publisher.join();
    }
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
    RUN_TEST(terminal_paths);
    RUN_TEST(revoked_while_connecting);
    RUN_TEST(waiter_and_publisher_race);
    return UNITY_END();
}
