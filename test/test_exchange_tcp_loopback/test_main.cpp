#include <Arduino.h>
#include <unity.h>
#include <EZModbus.h>

// A raw lwIP peer controls the exact TID and the order of the replies.
// No UART wiring or Wi-Fi required.
namespace {
using Modbus::Client;
using Result = Modbus::Client::Result;
constexpr uint16_t port = 15503;
ModbusHAL::TCP hal("127.0.0.1", port);
ModbusInterface::TCP master(hal, Modbus::CLIENT);
Client first(master), second(master), impatient(master, 30);
int listener = -1, peer = -1;

struct Answer {
    std::atomic<Result> result{Result::PENDING};
    uint16_t value = 0;
    static void record(Result result, const Modbus::Frame* reply, void* context) {
        auto& self = *static_cast<Answer*>(context);
        if (reply) self.value = reply->data[0];
        self.result = result;
    }
    Result wait() {
        auto start = xTaskGetTickCount();
        while (result == Result::PENDING && xTaskGetTickCount() - start < pdMS_TO_TICKS(2000))
            vTaskDelay(1);
        return result.load();
    }
} timeoutA, replyB, held, afterTimeout, lost, reconnected;

Modbus::Frame readRequest(uint16_t address) {
    Modbus::Frame frame;
    frame.type = Modbus::REQUEST;
    frame.slaveId = 255;
    frame.fc = Modbus::READ_HOLDING_REGISTERS;
    frame.regAddress = address;
    frame.regCount = 1;
    return frame;
}

bool acceptPeer(int seconds = 2) {
    fd_set read;
    FD_ZERO(&read);
    FD_SET(listener, &read);
    timeval timeout{seconds, 0};
    if (::select(listener + 1, &read, nullptr, nullptr, &timeout) != 1) return false;
    peer = ::accept(listener, nullptr, nullptr);
    return peer >= 0 && !::setsockopt(peer, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));
}

bool readFrame(uint16_t address, uint16_t& tid, uint8_t fc = 3) {
    uint8_t bytes[12];
    size_t read = 0;
    while (read < sizeof(bytes)) {
        auto n = ::recv(peer, bytes + read, sizeof(bytes) - read, 0);
        if (n <= 0) return false;
        read += n;
    }
    tid = (bytes[0] << 8) | bytes[1];
    const uint8_t expected[] = {0, 0, 0, 6, 255, fc, uint8_t(address >> 8), uint8_t(address), 0, 1};
    return !memcmp(bytes + 2, expected, sizeof(expected));
}

bool respond(uint16_t tid, uint16_t value) {
    const uint8_t bytes[] = {uint8_t(tid >> 8), uint8_t(tid), 0, 0, 0, 5, 255, 3, 2,
                             uint8_t(value >> 8), uint8_t(value)};
    return ::send(peer, bytes, sizeof(bytes), 0) == sizeof(bytes);
}

void disconnect_and_transaction_expiry_revoke_only_their_request() {
    ModbusHAL::ConnectionRequests<2> watches;
    auto* a = watches.bind(10, 1);
    auto* b = watches.bind(11, 2);
    Modbus::RequestToken first{a, 1}, second{b, 2};
    TEST_ASSERT_TRUE(first.valid() && second.valid());
    TEST_ASSERT_NULL(watches.bind(12, 3));
    watches.disconnect(10);
    TEST_ASSERT_FALSE(first.valid());
    TEST_ASSERT_TRUE(second.valid());
    Modbus::RequestToken replacement{watches.bind(12, 3), 3};
    TEST_ASSERT_EQUAL_PTR(a, replacement.source);
    a->revoke(1); // Late cleanup of the old transaction
    TEST_ASSERT_TRUE(replacement.valid());
    TEST_ASSERT_FALSE(first.valid());
    b->revoke(2); // Server safety timeout or queued response
    TEST_ASSERT_FALSE(second.valid());
    TEST_ASSERT_TRUE(replacement.valid());
}

void start_tcp() {
    TEST_ASSERT_EQUAL(ESP_OK, esp_netif_init());
    listener = ::socket(AF_INET, SOCK_STREAM, 0);
    TEST_ASSERT_TRUE(listener >= 0);
    sockaddr_in local{};
    local.sin_family = AF_INET;
    local.sin_port = htons(port);
    local.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    TEST_ASSERT_EQUAL(0, ::bind(listener, reinterpret_cast<sockaddr*>(&local), sizeof(local)));
    TEST_ASSERT_EQUAL(0, ::listen(listener, 1));
    TEST_ASSERT_TRUE(hal.begin());
    TEST_ASSERT_TRUE(acceptPeer());
    TEST_ASSERT_EQUAL(Modbus::Client::SUCCESS, first.begin());
    TEST_ASSERT_EQUAL(Modbus::Client::SUCCESS, second.begin());
    TEST_ASSERT_EQUAL(Modbus::Client::SUCCESS, impatient.begin());
}

void silent_peer_reports_response_timeout_with_defaults() {
    Modbus::Frame out;
    auto result = first.sendRequest(readRequest(9), out);
    uint16_t tid;
    TEST_ASSERT_TRUE(readFrame(9, tid));
    TEST_ASSERT_EQUAL(Result::ERR_TIMEOUT, result);
}

void late_response_is_not_delivered_to_next_client() {
    TEST_ASSERT_TRUE(first.sendRequest(readRequest(10), Answer::record, &timeoutA) == Result::SUCCESS);
    uint16_t a, b;
    // Establish which request is on the wire before another requester can take its turn.
    TEST_ASSERT_TRUE(readFrame(10, a));
    TEST_ASSERT_TRUE(second.sendRequest(readRequest(20), Answer::record, &replyB) == Result::SUCCESS);
    TEST_ASSERT_TRUE(timeoutA.wait() == Result::ERR_TIMEOUT);
    TEST_ASSERT_TRUE(readFrame(20, b));
    TEST_ASSERT_NOT_EQUAL(a, b);
    TEST_ASSERT_TRUE(respond(a, 111));
    TEST_ASSERT_TRUE(respond(b, 222));
    TEST_ASSERT_TRUE(replyB.wait() == Result::SUCCESS);
    TEST_ASSERT_EQUAL(222, replyB.value);
}

void queued_write_expires_before_send() {
    TEST_ASSERT_TRUE(first.sendRequest(readRequest(30), Answer::record, &held) == Result::SUCCESS);
    uint16_t tid;
    TEST_ASSERT_TRUE(readFrame(30, tid));
    auto write = readRequest(31);
    write.fc = Modbus::WRITE_REGISTER;
    write.data[0] = 123;
    Modbus::Frame out;
    TEST_ASSERT_TRUE(impatient.sendRequest(write, out) == Result::ERR_WAIT_TIMEOUT);
    TEST_ASSERT_TRUE(impatient.sendRequest(readRequest(32), Answer::record, &afterTimeout) == Result::SUCCESS);
    TEST_ASSERT_TRUE(respond(tid, 300));
    TEST_ASSERT_TRUE(readFrame(32, tid)); // No write to 31 before this read.
    TEST_ASSERT_TRUE(respond(tid, 320));
    TEST_ASSERT_TRUE(held.wait() == Result::SUCCESS);
    TEST_ASSERT_TRUE(afterTimeout.wait() == Result::SUCCESS);
    TEST_ASSERT_EQUAL(320, afterTimeout.value);
}

void next_request_reconnects() {
    auto write = readRequest(39);
    write.fc = Modbus::WRITE_REGISTER;
    write.data[0] = 1;
    TEST_ASSERT_EQUAL(Result::SUCCESS, first.sendRequest(write, Answer::record, &lost));
    uint16_t abandoned;
    TEST_ASSERT_TRUE(readFrame(39, abandoned, 6));
    TEST_ASSERT_EQUAL(Result::SUCCESS, second.sendRequest(readRequest(40), Answer::record, &reconnected));
    ::close(peer);
    peer = -1;
    TEST_ASSERT_EQUAL(Result::ERR_CONNECTION_LOST, lost.wait());
    TEST_ASSERT_TRUE(acceptPeer());
    uint16_t tid;
    TEST_ASSERT_TRUE(readFrame(40, tid));
    TEST_ASSERT_TRUE(respond(tid, 400));
    TEST_ASSERT_TRUE(reconnected.wait() == Result::SUCCESS);
    TEST_ASSERT_EQUAL(400, reconnected.value);
}

// Fill the downstream listen backlog so lwIP must retry the connection.
// The upstream writer goes away before we allow that connection to finish.
void bridge_drops_write_revoked_during_reconnect() {
    static ModbusHAL::TCP upstream(port + 1);
    static ModbusInterface::TCP server(upstream, Modbus::SERVER);
    static Modbus::Bridge bridge(server, master);
    static std::atomic<unsigned> admitted{0};
    TEST_ASSERT_TRUE(upstream.begin());
    TEST_ASSERT_EQUAL(Modbus::Bridge::SUCCESS, bridge.begin());
    TEST_ASSERT_EQUAL(ModbusInterface::IInterface::SUCCESS, server.setRcvCallback(
        [](const Modbus::Frame&, uint32_t, void*) { ++admitted; }));

    ::close(peer);
    peer = -1;
    auto start = xTaskGetTickCount();
    while (hal.isClientConnected() && xTaskGetTickCount() - start < pdMS_TO_TICKS(1000)) vTaskDelay(1);
    TEST_ASSERT_FALSE(hal.isClientConnected());
    auto connectTo = [](uint16_t dest) {
        int fd = ::socket(AF_INET, SOCK_STREAM, 0);
        sockaddr_in addr{};
        addr.sin_family = AF_INET;
        addr.sin_port = htons(dest);
        addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        if (::connect(fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) == 0) return fd;
        ::close(fd);
        return -1;
    };
    int filler = connectTo(port);
    int writer = connectTo(port + 1);
    TEST_ASSERT_TRUE(filler >= 0 && writer >= 0);
    const uint8_t write[] = {0, 7, 0, 0, 0, 6, 0, 6, 0, 41, 0, 42};
    TEST_ASSERT_EQUAL(sizeof(write), ::send(writer, write, sizeof(write), 0));
    start = xTaskGetTickCount();
    while (!admitted && xTaskGetTickCount() - start < pdMS_TO_TICKS(1000)) vTaskDelay(1);
    TEST_ASSERT_EQUAL(1, admitted.load());
    vTaskDelay(pdMS_TO_TICKS(50));
    TEST_ASSERT_FALSE(hal.isClientConnected());
    ::close(writer);
    start = xTaskGetTickCount();
    while (upstream.getActiveSocketCount() && xTaskGetTickCount() - start < pdMS_TO_TICKS(1000)) vTaskDelay(1);
    TEST_ASSERT_EQUAL(0, upstream.getActiveSocketCount());

    TEST_ASSERT_TRUE(acceptPeer()); // Remove the filler.
    ::close(filler);
    ::close(peer);
    // No other request has been submitted. Accept proves the write had
    // already started a reconnect before its upstream connection closed.
    TEST_ASSERT_TRUE(acceptPeer(5));
    static Answer next;
    TEST_ASSERT_EQUAL(Result::SUCCESS, first.sendRequest(readRequest(42), Answer::record, &next));
    uint16_t tid;
    TEST_ASSERT_TRUE(readFrame(42, tid)); // No write to 41 on this connection.
    TEST_ASSERT_TRUE(respond(tid, 420));
    TEST_ASSERT_EQUAL(Result::SUCCESS, next.wait());
    TEST_ASSERT_EQUAL(420, next.value);
}
}

void setup() {
    Serial.begin(115200);
    vTaskDelay(pdMS_TO_TICKS(1000));
    UNITY_BEGIN();
    RUN_TEST(disconnect_and_transaction_expiry_revoke_only_their_request);
    RUN_TEST(start_tcp);
    RUN_TEST(silent_peer_reports_response_timeout_with_defaults);
    RUN_TEST(late_response_is_not_delivered_to_next_client);
    RUN_TEST(queued_write_expires_before_send);
    RUN_TEST(next_request_reconnects);
    RUN_TEST(bridge_drops_write_revoked_during_reconnect);
    if (peer >= 0) ::close(peer);
    if (listener >= 0) ::close(listener);
    UNITY_END();
}

void loop() { vTaskDelay(pdMS_TO_TICKS(1000)); }
