#include <Arduino.h>
#include <unity.h>
#include <EZModbus.h>

// Same wiring as test_rtu_client_loopback.
#ifndef EZM_SERIAL
#define EZM_SERIAL Serial1
#define EZM_RX D5
#define EZM_TX D6
#define MBT_UART_NUM UART_NUM_2
#define MBT_RX D7
#define MBT_TX D8
#define MBT_DE -1
#endif

namespace {
using Modbus::Client;
using Result = Modbus::Client::Result;
ModbusHAL::UART::ArduinoConfig masterConfig = {
    .serial = EZM_SERIAL, .baud = 115200, .config = SERIAL_8N1, .rxPin = EZM_RX, .txPin = EZM_TX
};
ModbusHAL::UART::IDFConfig peerConfig = {
    .uartNum = MBT_UART_NUM, .baud = 115200, .config = ModbusHAL::UART::CONFIG_8N1,
    .rxPin = MBT_RX, .txPin = MBT_TX, .dePin = MBT_DE
};
ModbusHAL::UART masterUart(masterConfig), peerUart(peerConfig);
ModbusInterface::RTU master(masterUart, Modbus::MASTER, 300);
ModbusInterface::RTU peer(peerUart, Modbus::SLAVE);
Client patient(master, 1000);
std::atomic<uint32_t> writes{0};

Modbus::Frame readRequest(uint16_t address) {
    Modbus::Frame f;
    f.type = Modbus::REQUEST;
    f.fc = Modbus::READ_HOLDING_REGISTERS;
    f.regAddress = address;
    f.regCount = 1;
    f.slaveId = 1;
    return f;
}

void emulateSlave(const Modbus::Frame& frame, uint32_t id, void*) {
    if (frame.fc == Modbus::WRITE_REGISTER) ++writes;
    if (frame.regAddress == 99) return; // Silent
    if (frame.regAddress == 1) vTaskDelay(pdMS_TO_TICKS(160)); // Deliberately slow peer
    auto reply = frame;
    reply.type = Modbus::RESPONSE;
    reply.data[0] = 100 + frame.regAddress;
    if (peer.sendFrame(reply, id) != ModbusInterface::IInterface::SUCCESS) Serial.println("Peer reply rejected");
}

void detached_reply_and_cancelled_write() {
    Modbus::Frame out;
    {
        Client impatient(master, 40);
        TEST_ASSERT_EQUAL(Modbus::Client::SUCCESS, impatient.begin());
        TEST_ASSERT_TRUE(impatient.sendRequest(readRequest(1), out) == Result::ERR_WAIT_TIMEOUT);
        auto write = readRequest(2);
        write.fc = Modbus::WRITE_REGISTER;
        TEST_ASSERT_TRUE(impatient.sendRequest(write, out) == Result::ERR_WAIT_TIMEOUT);
    }
    TEST_ASSERT_TRUE(patient.sendRequest(readRequest(3), out) == Result::SUCCESS);
    TEST_ASSERT_EQUAL(103, out.data[0]);
    TEST_ASSERT_EQUAL(0, writes.load());
}

void no_reply_releases_bus() {
    Modbus::Frame out;
    TEST_ASSERT_TRUE(patient.sendRequest(readRequest(99), out) == Result::ERR_TIMEOUT);
    TEST_ASSERT_TRUE(patient.sendRequest(readRequest(4), out) == Result::SUCCESS);
    TEST_ASSERT_EQUAL(104, out.data[0]);
}

void callback_queues_next_and_ignores_blocking_budget() {
    struct State {
        std::atomic<unsigned> calls{0};
        Result blocking = Result::PENDING;
        Result next = Result::ERR_BUSY;
        uint16_t firstValue = 0;
        uint16_t secondValue = 0;
        Client* client = nullptr;
    } state;
    auto first = [](Result status, const Modbus::Frame* reply, void* context) {
        auto& s = *static_cast<State*>(context);
        Modbus::Frame ignored;
        s.blocking = s.client->sendRequest(readRequest(5), ignored);
        auto second = [](Result status, const Modbus::Frame* reply, void* context) {
            auto& s = *static_cast<State*>(context);
            if (status == Result::SUCCESS && reply) s.secondValue = reply->data[0];
            ++s.calls;
        };
        s.next = s.client->sendRequest(readRequest(6), second, context);
        if (status == Result::SUCCESS && reply) s.firstValue = reply->data[0];
        ++s.calls;
    };
    // Address 1 responds after 160 ms, well beyond this client's 10 ms budget.
    Result accepted;
    {
        Client client(master, 10);
        TEST_ASSERT_EQUAL(Modbus::Client::SUCCESS, client.begin());
        state.client = &client;
        accepted = client.sendRequest(readRequest(1), first, &state);
        const auto start = xTaskGetTickCount();
        while (state.calls.load() < 2 && xTaskGetTickCount() - start < pdMS_TO_TICKS(1500)) vTaskDelay(1);
    } // Join before Unity assertions (failure uses longjmp).
    TEST_ASSERT_TRUE(accepted == Result::SUCCESS);
    TEST_ASSERT_EQUAL(2, state.calls.load());
    TEST_ASSERT_TRUE(state.blocking == Result::ERR_BUSY);
    TEST_ASSERT_TRUE(state.next == Result::SUCCESS);
    TEST_ASSERT_EQUAL(101, state.firstValue);
    TEST_ASSERT_EQUAL(106, state.secondValue);
}

// A late FC03 reply already in the driver must be drained before the next
// request goes out. Both replies have the same size, slave and function.
void drain_late_reply_before_next_request() {
    struct State {
        Modbus::Frame late = readRequest(99);
        Result outcome = Result::PENDING;
        bool buffered = false;
    } state;
    state.late.type = Modbus::RESPONSE;
    state.late.data[0] = 199;
    auto cb = [](Result result, const Modbus::Frame*, void* ctx) {
        auto& s = *static_cast<State*>(ctx);
        s.outcome = result;
        // Hold the master task in its timeout callback until the real UART
        // has received the stale frame. The peer runs on a separate task.
        if (peer.sendFrame(s.late, 0) != ModbusInterface::IInterface::SUCCESS) return;
        const auto start = xTaskGetTickCount();
        while (masterUart.available() < 7 && xTaskGetTickCount() - start < pdMS_TO_TICKS(100))
            vTaskDelay(1);
        s.buffered = masterUart.available() >= 7;
    };
    Modbus::Frame out;
    Result accepted, next;
    {
        Client async(master, 10);
        TEST_ASSERT_EQUAL(Modbus::Client::SUCCESS, async.begin());
        accepted = async.sendRequest(readRequest(99), cb, &state);
        next = patient.sendRequest(readRequest(7), out);
    }
    TEST_ASSERT_EQUAL(Result::SUCCESS, accepted);
    TEST_ASSERT_EQUAL(Result::ERR_TIMEOUT, state.outcome);
    TEST_ASSERT_TRUE(state.buffered);
    TEST_ASSERT_EQUAL(Result::SUCCESS, next);
    TEST_ASSERT_EQUAL(107, out.data[0]);
}

void concurrent_clients_share_one_bus() {
    // Separate FreeRTOS callers must each get their own register value.
    static std::atomic<unsigned> done{0}, errors{0};
    auto poll = [](void* arg) {
        const auto address = static_cast<uint16_t>(reinterpret_cast<uintptr_t>(arg));
        {
            Client client(master);
            if (client.begin() != Client::SUCCESS) ++errors;
            for (unsigned i = 0; i < 10; ++i) {
                uint16_t value = 0;
                if (client.read(1, Modbus::HOLDING_REGISTER, address, 1, &value) != Client::SUCCESS ||
                    value != 100 + address) ++errors;
            }
        }
        ++done;
        vTaskDelete(nullptr);
    };
    unsigned started = 0;
    for (uintptr_t i = 0; i < Modbus::ExchangeQueue::Capacity; ++i)
        started += xTaskCreate(poll, "poll", 4096, reinterpret_cast<void*>(10 + i), 3, nullptr) == pdPASS;
    const auto start = xTaskGetTickCount();
    while (done != started && xTaskGetTickCount() - start < pdMS_TO_TICKS(5000)) vTaskDelay(1);
    TEST_ASSERT_EQUAL(Modbus::ExchangeQueue::Capacity, started);
    TEST_ASSERT_EQUAL(started, done.load());
    TEST_ASSERT_EQUAL(0, errors.load());
}

void destruction_joins_callback_and_withdraws_queued_write() {
    struct State {
        Client* client;
        Modbus::Frame write = readRequest(10);
        std::atomic<Result> queued{Result::PENDING};
        std::atomic<unsigned> finished{0};
    } state;
    state.write.fc = Modbus::WRITE_REGISTER;
    const auto before = writes.load();
    {
        Client client(master);
        TEST_ASSERT_EQUAL(Client::SUCCESS, client.begin());
        state.client = &client;
        auto cb = [](Result, const Modbus::Frame*, void* ctx) {
            auto& s = *static_cast<State*>(ctx);
            s.queued = s.client->sendRequest(s.write, [](Result, const Modbus::Frame*, void*) {});
            vTaskDelay(pdMS_TO_TICKS(100));
            s.finished = 1;
        };
        TEST_ASSERT_EQUAL(Result::SUCCESS, client.sendRequest(readRequest(8), cb, &state));
        const auto start = xTaskGetTickCount();
        while (state.queued == Result::PENDING && xTaskGetTickCount() - start < pdMS_TO_TICKS(500)) vTaskDelay(1);
    }
    const auto joined = state.finished.load();
    Modbus::Frame reply;
    TEST_ASSERT_EQUAL(Result::SUCCESS, patient.sendRequest(readRequest(9), reply));
    TEST_ASSERT_EQUAL(Result::SUCCESS, state.queued.load());
    TEST_ASSERT_EQUAL(1, joined);
    TEST_ASSERT_EQUAL(before, writes.load());
    TEST_ASSERT_EQUAL(109, reply.data[0]);
}

constexpr uint16_t port = 15502;
ModbusHAL::TCP tcpHal(port);
ModbusInterface::TCP server(tcpHal, Modbus::SERVER);
Modbus::Bridge bridge(server, master);
std::atomic<uint32_t> received{0};

int connectPeer() {
    int fd = ::socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0) return -1;
    sockaddr_in dest{};
    dest.sin_family = AF_INET;
    dest.sin_port = htons(port);
    inet_aton("127.0.0.1", &dest.sin_addr);
    timeval timeout{2, 0};
    ::setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));
    if (::connect(fd, reinterpret_cast<sockaddr*>(&dest), sizeof(dest)) == 0) return fd;
    ::close(fd);
    return -1;
}

void disconnected_writer_and_reused_tid() {
    TEST_ASSERT_EQUAL(ESP_OK, esp_netif_init());
    TEST_ASSERT_TRUE(tcpHal.begin());
    TEST_ASSERT_EQUAL(Modbus::Bridge::SUCCESS, bridge.begin());
    // Registered after the bridge, so the first request has already been submitted.
    TEST_ASSERT_EQUAL(ModbusInterface::IInterface::SUCCESS, server.setRcvCallback(
        [](const Modbus::Frame&, uint32_t, void*) { ++received; }));
    int a = connectPeer();
    TEST_ASSERT_TRUE(a >= 0);
    auto ignore = [](Result, const Modbus::Frame*, void*) {};
    const auto held = patient.sendRequest(readRequest(99), ignore);
    const auto before = writes.load();
    const uint8_t write[] = {0, 7, 0, 0, 0, 6, 1, 6, 0, 10, 0, 42};
    const auto sent = ::send(a, write, sizeof(write), 0);
    const auto start = xTaskGetTickCount();
    while (!received && xTaskGetTickCount() - start < pdMS_TO_TICKS(200)) vTaskDelay(1);
    const auto admitted = received.load();
    ::close(a);
    while (tcpHal.getActiveSocketCount() && xTaskGetTickCount() - start < pdMS_TO_TICKS(250)) vTaskDelay(1);
    const bool closed = tcpHal.getActiveSocketCount() == 0;
    int b = connectPeer();
    TEST_ASSERT_TRUE(b >= 0);
    const uint8_t read[] = {0, 7, 0, 0, 0, 6, 1, 3, 0, 8, 0, 1};
    uint8_t reply[11]{};
    size_t n = 0;
    if (::send(b, read, sizeof(read), 0) == sizeof(read)) {
        while (n < sizeof(reply)) {
            const auto part = ::recv(b, reply + n, sizeof(reply) - n, 0);
            if (part <= 0) break;
            n += part;
        }
    }
    ::close(b);
    TEST_ASSERT_TRUE(held == Result::SUCCESS);
    TEST_ASSERT_EQUAL(sizeof(write), sent);
    TEST_ASSERT_EQUAL(1, admitted);
    TEST_ASSERT_TRUE(closed);
    TEST_ASSERT_EQUAL(before, writes.load());
    const uint8_t expected[] = {0, 7, 0, 0, 0, 5, 1, 3, 2, 0, 108};
    TEST_ASSERT_EQUAL(sizeof(expected), n);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(expected, reply, sizeof(expected));
}

}

void start_bus() {
    TEST_ASSERT_EQUAL(ESP_OK, masterUart.begin());
    TEST_ASSERT_EQUAL(ESP_OK, peerUart.begin());
    TEST_ASSERT_EQUAL(ModbusInterface::IInterface::SUCCESS, peer.setRcvCallback(emulateSlave));
    TEST_ASSERT_EQUAL(ModbusInterface::IInterface::SUCCESS, peer.begin());
    TEST_ASSERT_EQUAL(Modbus::Client::SUCCESS, patient.begin());
}

void setup() {
    Serial.begin(115200);
    UNITY_BEGIN();
    RUN_TEST(start_bus);
    RUN_TEST(detached_reply_and_cancelled_write);
    RUN_TEST(no_reply_releases_bus);
    RUN_TEST(callback_queues_next_and_ignores_blocking_budget);
    RUN_TEST(drain_late_reply_before_next_request);
    RUN_TEST(concurrent_clients_share_one_bus);
    RUN_TEST(destruction_joins_callback_and_withdraws_queued_write);
    RUN_TEST(disconnected_writer_and_reused_tid);
    UNITY_END();
}

void loop() { delay(1000); }
