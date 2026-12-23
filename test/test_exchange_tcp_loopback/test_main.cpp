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

bool acceptPeer() {
    fd_set read;
    FD_ZERO(&read);
    FD_SET(listener, &read);
    timeval timeout{2, 0};
    if (::select(listener + 1, &read, nullptr, nullptr, &timeout) != 1) return false;
    peer = ::accept(listener, nullptr, nullptr);
    return peer >= 0 && !::setsockopt(peer, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));
}

bool readFrame(uint16_t address, uint16_t& tid) {
    uint8_t bytes[12];
    size_t read = 0;
    while (read < sizeof(bytes)) {
        auto n = ::recv(peer, bytes + read, sizeof(bytes) - read, 0);
        if (n <= 0) return false;
        read += n;
    }
    tid = (bytes[0] << 8) | bytes[1];
    const uint8_t expected[] = {0, 0, 0, 6, 255, 3, uint8_t(address >> 8), uint8_t(address), 0, 1};
    return !memcmp(bytes + 2, expected, sizeof(expected));
}

bool respond(uint16_t tid, uint16_t value) {
    const uint8_t bytes[] = {uint8_t(tid >> 8), uint8_t(tid), 0, 0, 0, 5, 255, 3, 2,
                             uint8_t(value >> 8), uint8_t(value)};
    return ::send(peer, bytes, sizeof(bytes), 0) == sizeof(bytes);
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
    TEST_ASSERT_EQUAL(Result::SUCCESS, first.sendRequest(readRequest(39), Answer::record, &lost));
    uint16_t abandoned;
    TEST_ASSERT_TRUE(readFrame(39, abandoned));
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
}

void setup() {
    Serial.begin(115200);
    vTaskDelay(pdMS_TO_TICKS(1000));
    UNITY_BEGIN();
    RUN_TEST(start_tcp);
    RUN_TEST(silent_peer_reports_response_timeout_with_defaults);
    RUN_TEST(late_response_is_not_delivered_to_next_client);
    RUN_TEST(queued_write_expires_before_send);
    RUN_TEST(next_request_reconnects);
    if (peer >= 0) ::close(peer);
    if (listener >= 0) ::close(listener);
    UNITY_END();
}

void loop() { vTaskDelay(pdMS_TO_TICKS(1000)); }
