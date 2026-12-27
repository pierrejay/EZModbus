#include <unity.h>
#include <thread>
#include "../test_exchange/host.hpp"
#include "apps/ModbusServer.cpp"
#include "apps/ModbusBridge.hpp"

namespace {
using namespace Modbus;

ExceptionCode readLimits(const Word&, uint16_t* out, const RequestInfo&) {
    out[0] = 10;
    out[1] = 30;
    return NULL_EXCEPTION;
}
ExceptionCode writeLimits(const Word&, const uint16_t* in, const RequestInfo&) {
    return in[0] <= in[1] ? NULL_EXCEPTION : ILLEGAL_DATA_VALUE;
}
std::atomic<uint16_t> temperature{42};
static_assert(!std::is_constructible_v<Word, RegisterType, uint16_t, uint16_t&>);
static_assert(!std::is_constructible_v<Word, RegisterType, uint16_t, std::atomic<uint32_t>&>);
static_assert(!std::is_constructible_v<Word, RegisterType, uint16_t, std::atomic<bool>*>);
constexpr Word words[] = {
    {HOLDING_REGISTER, 4, 2, readLimits, writeLimits},
    {INPUT_REGISTER, 4, temperature},
};
constexpr bool tableRules() {
    constexpr Word duplicate[] = {words[0], words[0]};
    constexpr Word reversed[] = {words[1], words[0]};
    return isValidWordTable(words)
        && !isValidWordTable(duplicate)
        && !isValidWordTable(reversed)
        && validWord({INPUT_REGISTER, 65534, 2, readLimits})
        && !validWord({INPUT_REGISTER, 65535, 2, readLimits})
        && !validWord({INPUT_REGISTER, 4, 2, readLimits, writeLimits})
        && !validWord({INPUT_REGISTER, 0, 126, readLimits})
        && !validWord({HOLDING_REGISTER, 0, 1, nullptr})
        && !validWord({DISCRETE_INPUT, 0, 1, readLimits, writeLimits})
        && !validWord({DISCRETE_INPUT, 0, 17, readLimits})
        && !validWord({COIL, 0, 17, readLimits})
        && !validWord({COIL, 4, 257, readLimits})
        && !validWord({COIL, 4, temperature})
        && !validWord({HOLDING_REGISTER, 0, 124, readLimits, writeLimits})
        && validWord({HOLDING_REGISTER, 0, 125, readLimits});
}

// GCC instruments inline function pointers under ASan, preventing constexpr
// null comparisons. Run the exact same checks at runtime in that build.
#if !defined(__SANITIZE_ADDRESS__) || defined(__clang__)
static_assert(tableRules());
#endif
void validate_table_rules() { TEST_ASSERT_TRUE(tableRules()); }

void build(WordStoreBase& store) {
    TEST_ASSERT_TRUE(store.freeze() == ServerResult::ERR_WORD_EMPTY);
    TEST_ASSERT_TRUE(store.add(words[1]) == ServerResult::SUCCESS);
    TEST_ASSERT_TRUE(store.add(words[0]) == ServerResult::SUCCESS);
    TEST_ASSERT_TRUE(store.add(words[0]) == ServerResult::ERR_WORD_OVERFLOW);
    TEST_ASSERT_NULL(store.table().data);
    TEST_ASSERT_TRUE(store.freeze() == ServerResult::SUCCESS);
    TEST_ASSERT_TRUE(store.freeze() == ServerResult::SUCCESS);
    TEST_ASSERT_TRUE(store.add(words[1]) == ServerResult::ERR_WORD_FROZEN);
    TEST_ASSERT_EQUAL(2, store.table().size);
    TEST_ASSERT_EQUAL(HOLDING_REGISTER, store.table().data[0].type);
    TEST_ASSERT_EQUAL_PTR(&temperature, store.table().data[1].userCtx);
}

void both_stores_freeze_the_same_table() {
    WordStore tooLarge(SIZE_MAX);
    TEST_ASSERT_TRUE(tooLarge.add(words[0]) == ServerResult::ERR_NO_MEMORY);
    TEST_ASSERT_TRUE(tooLarge.freeze() == ServerResult::ERR_NO_MEMORY);
    TEST_ASSERT_NULL(tooLarge.table().data);
    WordStore empty(0);
    TEST_ASSERT_TRUE(empty.add(words[0]) == ServerResult::ERR_WORD_OVERFLOW);
    TEST_ASSERT_TRUE(empty.freeze() == ServerResult::ERR_WORD_EMPTY);
    WordStore<2> fixed;
    WordStore heap(2);
    build(fixed);
    build(heap);
}

void overlaps_fail_at_freeze_in_both_stores() {
    WordStore<2> fixed;
    WordStore heap(2);
    for (WordStoreBase* b : {static_cast<WordStoreBase*>(&fixed), static_cast<WordStoreBase*>(&heap)}) {
        TEST_ASSERT_TRUE(b->add({}) == ServerResult::ERR_WORD_INVALID);
        TEST_ASSERT_TRUE(b->add(words[0]) == ServerResult::SUCCESS);
        TEST_ASSERT_TRUE(b->add({HOLDING_REGISTER, 5, 2, readLimits}) == ServerResult::SUCCESS);
        TEST_ASSERT_TRUE(b->freeze() == ServerResult::ERR_WORD_OVERLAP);
        TEST_ASSERT_NULL(b->table().data);
    }
}
Frame request(FunctionCode fc, uint16_t start, uint16_t count) {
    Frame f;
    f.type = REQUEST;
    f.fc = fc;
    f.slaveId = 7;
    f.regAddress = start;
    f.regCount = count;
    return f;
}

void invalid_handler_results_become_device_failure() {
    const Word word{HOLDING_REGISTER, 0, 1, [](const Word&, uint16_t* out, const RequestInfo& req) {
        out[0] = 123;
        return static_cast<ExceptionCode>(req.slaveId == 1 ? 9 : 256);
    }};
    Frame f = request(READ_HOLDING_REGISTERS, 0, 1), reply;
    for (uint8_t id : {1, 2}) {
        f.slaveId = id;
        detail::dispatch({&word, 1}, f, reply);
        TEST_ASSERT_EQUAL(SLAVE_DEVICE_FAILURE, reply.exceptionCode);
        TEST_ASSERT_EQUAL(0, reply.data[0]);
        TEST_ASSERT_EQUAL(ModbusCodec::SUCCESS, ModbusCodec::isValidFrame(reply));
    }
    reply.exceptionCode = static_cast<ExceptionCode>(257);
    TEST_ASSERT_EQUAL(ModbusCodec::ERR_INVALID_EXCEPTION, ModbusCodec::isValidFrame(reply));
    reply.exceptionCode = ILLEGAL_FUNCTION;
    reply.fc = static_cast<FunctionCode>(259);
    TEST_ASSERT_EQUAL(ModbusCodec::ERR_INVALID_FC, ModbusCodec::isValidFrame(reply));
}

struct Trace {
    RequestInfo first{}, last{};
    unsigned calls = 0;
    int failAt = -1;
    const uint16_t* buffer = nullptr;
    uint16_t state[3]{};

    ExceptionCode record(const RequestInfo& info, const uint16_t* values) {
        if (!calls++) first = info;
        last = info;
        buffer = values;
        return info.wordIndex == failAt ? ILLEGAL_DATA_VALUE : NULL_EXCEPTION;
    }
};

ExceptionCode readTrace(const Word& w, uint16_t* out, const RequestInfo& info) {
    for (unsigned i = 0; i < w.nbRegs; ++i) out[i] = w.startAddr + i;
    return w.ctx<Trace>()->record(info, out);
}
ExceptionCode writeTrace(const Word& w, const uint16_t* in, const RequestInfo& info) {
    auto& t = *w.ctx<Trace>();
    auto result = t.record(info, in);
    if (result == NULL_EXCEPTION && info.wordIndex < 3) t.state[info.wordIndex] = *in;
    return result;
}

void typed_cells_keep_registers_and_bits_separate() {
    std::atomic<bool> relay{false}, alarm{true};
    std::atomic<uint16_t> value{42};
    const Word map[] = {{COIL, 1, relay}, {DISCRETE_INPUT, 1, alarm}, {HOLDING_REGISTER, 1, value}};
    WordTable table{map, 3};
    TEST_ASSERT_TRUE(table.validate() == ServerResult::SUCCESS);
    TEST_ASSERT_FALSE(validWord({HOLDING_REGISTER, 1, relay}));
    Frame out;
    auto f = request(WRITE_COIL, 1, 1);
    f.data[0] = 1;
    detail::dispatch(table, f, out);
    TEST_ASSERT_TRUE(relay.load() && alarm.load() && out.getCoil(0));
    f.data[0] = 0;
    detail::dispatch(table, f, out);
    TEST_ASSERT_TRUE(!relay.load() && alarm.load() && !out.getCoil(0));
    detail::dispatch(table, request(READ_DISCRETE_INPUTS, 1, 1), out);
    TEST_ASSERT_TRUE(out.getCoil(0));
    f.fc = WRITE_REGISTER;
    f.data[0] = 65535;
    detail::dispatch(table, f, out);
    TEST_ASSERT_EQUAL(65535, value.load());
}

void sparse_ranges_count_words_and_reject_partial_access() {
    Trace t;
    const Word map[] = {
        {INPUT_REGISTER, 10, 2, readTrace, nullptr, &t},
        {INPUT_REGISTER, 14, 1, readTrace, nullptr, &t},
    };
    WordTable table{map, 2};
    Frame out;
    auto read = [&](uint16_t address, uint16_t count, bool strict = false) {
        t = {};
        out.data.fill(99);
        detail::dispatch(table, request(READ_INPUT_REGISTERS, address, count), out, strict);
        return out.exceptionCode;
    };
    TEST_ASSERT_EQUAL(ILLEGAL_DATA_ADDRESS, read(8, 8, true));
    TEST_ASSERT_EQUAL(0, t.calls);
    TEST_ASSERT_EQUAL(ILLEGAL_DATA_ADDRESS, read(11, 5));
    TEST_ASSERT_EQUAL(0, t.calls);
    TEST_ASSERT_EQUAL(ILLEGAL_DATA_ADDRESS, read(8, 3));
    TEST_ASSERT_EQUAL(0, t.calls);
    TEST_ASSERT_EQUAL(NULL_EXCEPTION, read(8, 8));
    TEST_ASSERT_TRUE(t.first.isFirst() && !t.first.isLast() && !t.first.isSingle());
    TEST_ASSERT_TRUE(t.last.isLast() && !t.last.isFirst() && t.last.hasGaps());
    TEST_ASSERT_EQUAL(8, t.last.startAddr);
    TEST_ASSERT_EQUAL(8, t.last.regCount);
    TEST_ASSERT_EQUAL(7, t.last.slaveId);
    TEST_ASSERT_EQUAL(2, t.last.wordCount);
    const uint16_t expected[] = {0, 0, 10, 11, 0, 0, 14, 0};
    TEST_ASSERT_EQUAL_UINT16_ARRAY(expected, out.data.data(), 8);
    TEST_ASSERT_EQUAL_PTR(&out.data[6], t.buffer);
    TEST_ASSERT_EQUAL(NULL_EXCEPTION, read(9, 4));
    TEST_ASSERT_TRUE(t.first.isSingle() && t.first.isFirst() && t.first.isLast() && t.first.hasGaps());
    TEST_ASSERT_EQUAL(NULL_EXCEPTION, read(12, 2));
    TEST_ASSERT_EQUAL(0, t.calls);
    TEST_ASSERT_EQUAL(0, out.data[0]);
}

void grouped_writes_check_all_rights_then_stop_on_error() {
    Trace t;
    const Word map[] = {
        {HOLDING_REGISTER, 0, 1, readTrace, writeTrace, &t},
        {HOLDING_REGISTER, 1, 1, readTrace, writeTrace, &t},
        {HOLDING_REGISTER, 2, 1, readTrace, writeTrace, &t},
        {HOLDING_REGISTER, 3, 1, readTrace, nullptr, &t},
    };
    WordTable table{map, 4};
    auto f = request(WRITE_MULTIPLE_REGISTERS, 0, 4);
    f.data[0] = 10; f.data[1] = 20; f.data[2] = 30;
    Frame out;
    detail::dispatch(table, f, out);
    TEST_ASSERT_EQUAL(ILLEGAL_DATA_ADDRESS, out.exceptionCode);
    TEST_ASSERT_EQUAL(0, t.calls);
    f.regCount = 3;
    for (int fail : {0, 1}) {
        t = {};
        t.failAt = fail;
        detail::dispatch(table, f, out);
        TEST_ASSERT_EQUAL(ILLEGAL_DATA_VALUE, out.exceptionCode);
        TEST_ASSERT_EQUAL(fail + 1, t.calls);
        TEST_ASSERT_FALSE(t.last.isLast());
        TEST_ASSERT_EQUAL(fail ? 10 : 0, t.state[0]);
        TEST_ASSERT_EQUAL(0, t.state[1]);
        TEST_ASSERT_EQUAL(0, t.state[2]);
        TEST_ASSERT_EQUAL_PTR(&f.data[fail], t.buffer);
    }
    t = {};
    f.regCount = 1;
    detail::dispatch(table, f, out);
    TEST_ASSERT_TRUE(t.first.isSingle());
    TEST_ASSERT_EQUAL(WRITE_MULTIPLE_REGISTERS, t.first.functionCode());
    f.fc = WRITE_REGISTER;
    detail::dispatch(table, f, out);
    TEST_ASSERT_EQUAL(10, out.data[0]);
    TEST_ASSERT_EQUAL(WRITE_REGISTER, t.last.functionCode());
    t = {};
    t.failAt = 1;
    detail::dispatch(table, request(READ_HOLDING_REGISTERS, 0, 3), out);
    TEST_ASSERT_EQUAL(2, t.calls);
    TEST_ASSERT_EQUAL(ILLEGAL_DATA_VALUE, out.exceptionCode);
    TEST_ASSERT_EQUAL(0, out.data[1]);
}

void maximum_register_widths_and_address_boundary() {
    Trace t;
    const Word map[] = {
        {HOLDING_REGISTER, 0, 123, readTrace, writeTrace, &t},
        {INPUT_REGISTER, 65411, 125, readTrace, nullptr, &t},
    };
    WordTable table{map, 2};
    TEST_ASSERT_TRUE(table.validate() == ServerResult::SUCCESS);
    Frame out;
    detail::dispatch(table, request(READ_INPUT_REGISTERS, 65411, 125), out);
    TEST_ASSERT_EQUAL(NULL_EXCEPTION, out.exceptionCode);
    TEST_ASSERT_EQUAL(65535, out.data[124]);
    TEST_ASSERT_TRUE(t.last.isSingle() && !t.last.hasGaps());
    detail::dispatch(table, request(READ_INPUT_REGISTERS, 65412, 125), out);
    TEST_ASSERT_EQUAL(ILLEGAL_DATA_ADDRESS, out.exceptionCode);
    auto f = request(WRITE_MULTIPLE_REGISTERS, 0, 123);
    detail::dispatch(table, f, out);
    TEST_ASSERT_EQUAL(NULL_EXCEPTION, out.exceptionCode);
    TEST_ASSERT_EQUAL_PTR(f.data.data(), t.buffer);
    f.regCount = 124;
    detail::dispatch(table, f, out);
    TEST_ASSERT_EQUAL(ILLEGAL_DATA_VALUE, out.exceptionCode);
    TEST_ASSERT_EQUAL(2, t.calls);
}

void packed_coils_preserve_offsets_and_large_word_counts() {
    Trace t;
    WordStore store(300);
    for (uint16_t i = 0; i < 300; ++i)
        TEST_ASSERT_TRUE(store.add({COIL, i, 1, readTrace, writeTrace, &t}) == ServerResult::SUCCESS);
    TEST_ASSERT_TRUE(store.freeze() == ServerResult::SUCCESS);
    Frame out;
    detail::dispatch(store.table(), request(READ_COILS, 0, 300), out);
    TEST_ASSERT_EQUAL(300, t.last.wordCount);
    TEST_ASSERT_EQUAL(299, t.last.wordIndex);
    TEST_ASSERT_TRUE(t.last.isLast() && !out.getCoil(0) && out.getCoil(299));
    t = {};
    auto f = request(WRITE_MULTIPLE_COILS, 0, 300);
    f.data[0] = 5;
    detail::dispatch(store.table(), f, out);
    TEST_ASSERT_EQUAL(NULL_EXCEPTION, out.exceptionCode);
    TEST_ASSERT_EQUAL(300, t.calls);
    TEST_ASSERT_EQUAL(1, t.state[0]);
    TEST_ASSERT_EQUAL(0, t.state[1]);
    TEST_ASSERT_EQUAL(1, t.state[2]);
}

void sparse_bit_banks_cross_packed_boundaries() {
    struct Relays {
        uint16_t values[16]{};
        bool fail = false;
        int writes = 0;
    } relays;
    auto read = [](const Word& w, uint16_t* out, const RequestInfo&) {
        auto& r = *w.ctx<Relays>();
        std::copy_n(r.values, 16, out);
        return r.fail ? SLAVE_DEVICE_FAILURE : NULL_EXCEPTION;
    };
    auto write = [](const Word& w, const uint16_t* in, const RequestInfo& req) {
        if (!req.hasGaps() || !req.isSingle()) return ILLEGAL_DATA_VALUE;
        auto& r = *w.ctx<Relays>();
        std::copy_n(in, 16, r.values);
        ++r.writes;
        return NULL_EXCEPTION;
    };
    const Word map[] = {{COIL, 65520, 16, read, write, &relays}};
    WordTable table{map, 1};
    TEST_ASSERT_TRUE(table.validate() == ServerResult::SUCCESS);
    TEST_ASSERT_FALSE(validWord({COIL, 0, 17, read, write, &relays}));
    auto f = request(WRITE_MULTIPLE_COILS, 65505, 31);
    f.data[0] = 0xffff; // 15 ignored bits, then relay 0.
    f.data[1] = 0x4001; // Relays 1 and 15.
    Frame out;
    detail::dispatch(table, f, out, false);
    TEST_ASSERT_EQUAL(NULL_EXCEPTION, out.exceptionCode);
    for (int i = 0; i < 16; ++i)
        TEST_ASSERT_EQUAL(i == 0 || i == 1 || i == 15, relays.values[i]);
    ++f.regCount;
    detail::dispatch(table, f, out, false);
    TEST_ASSERT_EQUAL(ILLEGAL_DATA_ADDRESS, out.exceptionCode);
    TEST_ASSERT_EQUAL(1, relays.writes);
    f = request(READ_COILS, 65505, 31);
    detail::dispatch(table, f, out, false);
    TEST_ASSERT_EQUAL(NULL_EXCEPTION, out.exceptionCode);
    TEST_ASSERT_EQUAL_HEX16(0x8000, out.data[0]);
    TEST_ASSERT_EQUAL_HEX16(0x4001, out.data[1]);
    relays.fail = true;
    detail::dispatch(table, f, out, false);
    TEST_ASSERT_EQUAL(SLAVE_DEVICE_FAILURE, out.exceptionCode);
    TEST_ASSERT_EQUAL(0, out.data[0] | out.data[1]);
}

struct FakeInterface : ModbusInterface::IInterface {
    explicit FakeInterface(bool tcp = false) {
        _role = SERVER;
        _catchAllSlaveIds = tcp;
        _extendedSlaveIds = tcp;
    }
    void setCatchAll(bool value) { _catchAllSlaveIds = value; }
    void asMaster() { _role = MASTER; }
    bool open = true;
    bool fail = false;
    std::function<void()> duringBegin;
    unsigned transmissions = 0;
    uint32_t lastId = 0;
    Frame reply;
    Result begin() override {
        if (duringBegin) duringBegin();
        return fail ? ERR_INIT_FAILED : SUCCESS;
    }
    bool isExchangeOpen(uint32_t) override { return open; }
    Result sendFrame(const Frame& frame, uint32_t id) override {
        reply = frame;
        lastId = id;
        ++transmissions;
        return SUCCESS;
    }
};

void startup_is_transactional_and_store_is_frozen() {
    FakeInterface a, b;
    WordStore<2> store;
    {
        Server server({&a, &b}, store, 7);
        TEST_ASSERT_TRUE(server.begin() == ServerResult::ERR_WORD_EMPTY);
        TEST_ASSERT_TRUE(store.add(words[1]) == ServerResult::SUCCESS);
        TEST_ASSERT_TRUE(store.add(words[0]) == ServerResult::SUCCESS);
        b.fail = true;
        TEST_ASSERT_TRUE(server.begin() == ServerResult::ERR_INIT_FAILED);
        const auto f = request(READ_INPUT_REGISTERS, 4, 1);
        TEST_ASSERT_EQUAL(FakeInterface::ERR_NO_CALLBACKS, a.notifyCallbacks(f, 1));
        b.fail = false;
        TEST_ASSERT_TRUE(server.begin() == ServerResult::SUCCESS);
        TEST_ASSERT_TRUE(server.begin() == ServerResult::SUCCESS);
        TEST_ASSERT_TRUE(store.add(words[0]) == ServerResult::ERR_WORD_FROZEN);
        a.notifyCallbacks(f, 15);
        TEST_ASSERT_EQUAL(1, a.transmissions);
        TEST_ASSERT_EQUAL(15, a.lastId);
        TEST_ASSERT_EQUAL(42, a.reply.data[0]);
        b.notifyCallbacks(f, 16);
        TEST_ASSERT_EQUAL(16, b.lastId);
        TEST_ASSERT_EQUAL(42, b.reply.data[0]);
    }
    TEST_ASSERT_EQUAL(FakeInterface::ERR_NO_CALLBACKS, b.notifyCallbacks({}, 1));
    TEST_ASSERT_EQUAL(FakeInterface::ERR_NO_CALLBACKS, a.notifyCallbacks({}, 1));
    Server invalid({&a, &a}, words);
    TEST_ASSERT_TRUE(invalid.begin() == ServerResult::ERR_INIT_FAILED);
}

void early_requests_get_busy_without_executing_writes() {
    FakeInterface tcp(true), rtu;
    std::atomic<uint16_t> value{42};
    const Word map[] = {{HOLDING_REGISTER, 0, value}};
    Server server({&tcp, &rtu}, map, 7);
    auto write = request(WRITE_REGISTER, 0, 1);
    write.data[0] = 100;
    tcp.duringBegin = [&] { tcp.notifyCallbacks(write, 1); };
    rtu.duringBegin = [&] {
        tcp.notifyCallbacks(write, 2);
        auto broadcast = write;
        broadcast.slaveId = 0;
        rtu.notifyCallbacks(broadcast, 0);
    };
    rtu.fail = true;
    TEST_ASSERT_TRUE(server.begin() == ServerResult::ERR_INIT_FAILED);
    TEST_ASSERT_EQUAL(2, tcp.transmissions);
    TEST_ASSERT_EQUAL(2, tcp.lastId);
    TEST_ASSERT_EQUAL(SLAVE_DEVICE_BUSY, tcp.reply.exceptionCode);
    TEST_ASSERT_EQUAL(0, rtu.transmissions);
    TEST_ASSERT_EQUAL(42, value.load());
    TEST_ASSERT_EQUAL(FakeInterface::ERR_NO_CALLBACKS, tcp.notifyCallbacks(write, 3));
    rtu.fail = false;
    TEST_ASSERT_TRUE(server.begin() == ServerResult::SUCCESS);
    TEST_ASSERT_EQUAL(4, tcp.transmissions);
    TEST_ASSERT_EQUAL(42, value.load());
    tcp.notifyCallbacks(write, 4);
    TEST_ASSERT_EQUAL(NULL_EXCEPTION, tcp.reply.exceptionCode);
    TEST_ASSERT_EQUAL(100, value.load());
}

void reject_invalid_bindings_and_preserve_explicit_catch_all() {
    FakeInterface tcp(true), rtu, other;
    Server bad({&tcp, &rtu}, words, 250);
    TEST_ASSERT_TRUE(bad.begin() == ServerResult::ERR_INIT_FAILED);
    Server truncated(other, words, 256);
    TEST_ASSERT_TRUE(truncated.begin() == ServerResult::ERR_INIT_FAILED);
    Server tooMany({&tcp, &rtu, &other}, words);
    TEST_ASSERT_TRUE(tooMany.begin() == ServerResult::ERR_INIT_FAILED);
    Server wildcard(rtu, words, 0, false);
    TEST_ASSERT_TRUE(wildcard.begin() == ServerResult::SUCCESS);
    auto f = request(READ_INPUT_REGISTERS, 3, 2);
    f.slaveId = 247;
    rtu.notifyCallbacks(f, 1);
    TEST_ASSERT_EQUAL(1, rtu.transmissions);
    TEST_ASSERT_EQUAL(NULL_EXCEPTION, rtu.reply.exceptionCode);
    TEST_ASSERT_EQUAL(0, rtu.reply.data[0]);
    TEST_ASSERT_EQUAL(42, rtu.reply.data[1]);
}

void rtu_broadcast_and_tcp_unit_zero_are_distinct() {
    FakeInterface rtu, tcp(true);
    Trace t;
    const Word map[] = {{HOLDING_REGISTER, 0, 1, readTrace, writeTrace, &t}};
    Server server({&rtu, &tcp}, map, 8);
    TEST_ASSERT_TRUE(server.begin() == ServerResult::SUCCESS);
    auto f = request(WRITE_REGISTER, 0, 1);
    f.data[0] = 15;
    rtu.notifyCallbacks(f, 1); // Addressed to 7, not 8.
    TEST_ASSERT_EQUAL(0, t.calls);
    f.slaveId = 0;
    rtu.notifyCallbacks(f, 2);
    TEST_ASSERT_EQUAL(1, t.calls);
    TEST_ASSERT_TRUE(t.last.isBroadcast());
    TEST_ASSERT_EQUAL(0, rtu.transmissions);
    tcp.notifyCallbacks(f, 3);
    TEST_ASSERT_EQUAL(2, t.calls);
    TEST_ASSERT_FALSE(t.last.isBroadcast());
    TEST_ASSERT_EQUAL(15, tcp.reply.data[0]);
    TEST_ASSERT_EQUAL(0, tcp.reply.slaveId);
    f.fc = READ_HOLDING_REGISTERS;
    rtu.notifyCallbacks(f, 4);
    TEST_ASSERT_EQUAL(2, t.calls);
    tcp.open = false;
    tcp.notifyCallbacks(f, 5);
    TEST_ASSERT_EQUAL(2, t.calls);
    tcp.open = true;
    f.exceptionCode = ILLEGAL_DATA_VALUE;
    tcp.notifyCallbacks(f, 6);
    TEST_ASSERT_EQUAL(ILLEGAL_DATA_VALUE, tcp.reply.exceptionCode);
    TEST_ASSERT_EQUAL(2, t.calls);
}

void custom_transport_filter_does_not_change_broadcast_semantics() {
    FakeInterface serial, extended(true);
    serial.setCatchAll(true);
    extended.setCatchAll(false);
    Trace trace;
    const Word map[] = {{HOLDING_REGISTER, 0, 1, readTrace, writeTrace, &trace}};
    Server serialServer(serial, map, 8);
    Server unitServer(extended, map, 0);
    TEST_ASSERT_TRUE(serialServer.begin() == Server::SUCCESS);
    TEST_ASSERT_TRUE(unitServer.begin() == Server::SUCCESS);
    TEST_ASSERT_FALSE(serialServer.setSlaveId(248));

    auto write = request(WRITE_REGISTER, 0, 1);
    write.slaveId = 0;
    serial.notifyCallbacks(write, 1);
    TEST_ASSERT_EQUAL(1, trace.calls);
    TEST_ASSERT_TRUE(trace.last.isBroadcast());
    TEST_ASSERT_EQUAL(0, serial.transmissions);
    extended.notifyCallbacks(write, 2);
    TEST_ASSERT_EQUAL(2, trace.calls);
    TEST_ASSERT_FALSE(trace.last.isBroadcast());
    TEST_ASSERT_EQUAL(1, extended.transmissions);
    TEST_ASSERT_TRUE(unitServer.setSlaveId(248));
    extended.notifyCallbacks(write, 3);
    TEST_ASSERT_EQUAL(2, trace.calls);
    TEST_ASSERT_EQUAL(1, extended.transmissions);
}

void tcp_claim_rolls_back_and_rtu_servers_share_by_address() {
    FakeInterface tcp(true), rtu, master;
    master.asMaster();
    Server both({&rtu, &tcp}, words, 7);
    {
        Bridge bridge(tcp, master);
        TEST_ASSERT_EQUAL(Bridge::SUCCESS, bridge.begin());
        TEST_ASSERT_TRUE(both.begin() == Server::ERR_BUSY);
        TEST_ASSERT_EQUAL(FakeInterface::ERR_NO_CALLBACKS, rtu.notifyCallbacks({}, 1));
    }
    TEST_ASSERT_TRUE(both.begin() == Server::SUCCESS);
    Bridge bridge(tcp, master);
    TEST_ASSERT_EQUAL(Bridge::ERR_INIT_FAILED, bridge.begin());
    Server duplicate(tcp, words);
    TEST_ASSERT_TRUE(duplicate.begin() == Server::ERR_BUSY);
    Server other(rtu, words, 8);
    TEST_ASSERT_TRUE(other.begin() == Server::SUCCESS);
    auto f = request(READ_INPUT_REGISTERS, 4, 1);
    rtu.notifyCallbacks(f, 1);
    TEST_ASSERT_EQUAL(1, rtu.transmissions);
    TEST_ASSERT_FALSE(both.setSlaveId(250));
    TEST_ASSERT_FALSE(both.setSlaveId(256));
    TEST_ASSERT_FALSE(both.setSlaveId(uint64_t{1} << 32));
    TEST_ASSERT_FALSE(both.setSlaveId(-1));
    TEST_ASSERT_FALSE(both.setSlaveId(false));
    TEST_ASSERT_EQUAL(7, both.getSlaveId());
    TEST_ASSERT_TRUE(both.setSlaveId(9));
    rtu.notifyCallbacks(f, 2);
    TEST_ASSERT_EQUAL(1, rtu.transmissions);
    for (auto id : {8, 9}) {
        f.slaveId = id;
        rtu.notifyCallbacks(f, id);
        TEST_ASSERT_EQUAL(id, rtu.lastId);
    }
    TEST_ASSERT_EQUAL(3, rtu.transmissions);
}

void busy_server_filters_addresses_before_answering() {
    struct Gate { std::atomic<bool> entered{false}, release{false}; } gate;
    const Word map[] = {{INPUT_REGISTER, 0, 1,
        [](const Word& w, uint16_t*, const RequestInfo&) {
            auto& g = *w.ctx<Gate>();
            g.entered = true;
            while (!g.release) std::this_thread::yield();
            return NULL_EXCEPTION;
        }, nullptr, &gate}};
    for (auto timeout : {0, 5}) {
        gate.entered = gate.release = false;
        FakeInterface tcp(true), rtu;
        Server server({&tcp, &rtu}, map, 7, true, timeout);
        TEST_ASSERT_TRUE(server.begin() == Server::SUCCESS);
        auto f = request(READ_INPUT_REGISTERS, 0, 1);
        std::thread holder([&] { tcp.notifyCallbacks(f, 1); });
        while (!gate.entered) std::this_thread::yield();
        rtu.notifyCallbacks(f, 2);
        f.slaveId = 8;
        rtu.notifyCallbacks(f, 3);
        f.slaveId = 0;
        f.fc = WRITE_REGISTER;
        rtu.notifyCallbacks(f, 4);
        gate.release = true;
        holder.join();
        TEST_ASSERT_EQUAL(1, rtu.transmissions);
        TEST_ASSERT_EQUAL(2, rtu.lastId);
        TEST_ASSERT_EQUAL(SLAVE_DEVICE_BUSY, rtu.reply.exceptionCode);
    }
}

void simultaneous_interfaces_serialize_their_handlers() {
    struct Shared {
        std::atomic<int> active{0}, calls{0}, collisions{0};
    } shared;
    auto read = [](const Word& w, uint16_t* out, const RequestInfo& req) {
        auto& state = *w.ctx<Shared>();
        if (++state.active != 1) ++state.collisions;
        std::this_thread::yield();
        out[0] = req.slaveId;
        ++state.calls;
        --state.active;
        return NULL_EXCEPTION;
    };
    FakeInterface rtu, tcp(true);
    const Word map[] = {{INPUT_REGISTER, 0, 1, read, nullptr, &shared}};
    Server server({&rtu, &tcp}, map, 7);
    TEST_ASSERT_TRUE(server.begin() == ServerResult::SUCCESS);
    auto run = [](FakeInterface& iface, uint8_t id) {
        auto f = request(READ_INPUT_REGISTERS, 0, 1);
        f.slaveId = id;
        for (int i = 0; i < 500; ++i) iface.notifyCallbacks(f, i);
    };
    std::thread a(run, std::ref(rtu), 7), b(run, std::ref(tcp), 255);
    a.join();
    b.join();
    TEST_ASSERT_EQUAL(1000, shared.calls.load());
    TEST_ASSERT_EQUAL(0, shared.collisions.load());
    TEST_ASSERT_EQUAL(7, rtu.reply.data[0]);
    TEST_ASSERT_EQUAL(255, tcp.reply.data[0]);
}

}

int main() {
    UNITY_BEGIN();
    RUN_TEST(validate_table_rules);
    RUN_TEST(invalid_handler_results_become_device_failure);
    RUN_TEST(typed_cells_keep_registers_and_bits_separate);
    RUN_TEST(both_stores_freeze_the_same_table);
    RUN_TEST(overlaps_fail_at_freeze_in_both_stores);
    RUN_TEST(sparse_ranges_count_words_and_reject_partial_access);
    RUN_TEST(grouped_writes_check_all_rights_then_stop_on_error);
    RUN_TEST(maximum_register_widths_and_address_boundary);
    RUN_TEST(sparse_bit_banks_cross_packed_boundaries);
    RUN_TEST(packed_coils_preserve_offsets_and_large_word_counts);
    RUN_TEST(startup_is_transactional_and_store_is_frozen);
    RUN_TEST(early_requests_get_busy_without_executing_writes);
    RUN_TEST(reject_invalid_bindings_and_preserve_explicit_catch_all);
    RUN_TEST(rtu_broadcast_and_tcp_unit_zero_are_distinct);
    RUN_TEST(custom_transport_filter_does_not_change_broadcast_semantics);
    RUN_TEST(tcp_claim_rolls_back_and_rtu_servers_share_by_address);
    RUN_TEST(busy_server_filters_addresses_before_answering);
    RUN_TEST(simultaneous_interfaces_serialize_their_handlers);
    return UNITY_END();
}
