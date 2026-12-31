#include <Arduino.h>
#include <unity.h>
#include <EZModbus.h>
#include "utils/ModbusLogger.hpp"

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
ModbusHAL::TCP listener(15510), socketHal("127.0.0.1", 15510);
ModbusInterface::TCP tcpServer(listener, Modbus::SERVER), tcpMaster(socketHal, Modbus::CLIENT);
Client serialClient(master), tcpClient(tcpMaster);

using Modbus::Word;
using Modbus::RequestInfo;
using Modbus::ExceptionCode;
using Modbus::HOLDING_REGISTER;
using Modbus::NULL_EXCEPTION;

// Only accessed by this server's serialized callbacks.
uint16_t limits[] = {10, 30};
std::atomic<uint16_t> mode{0}, relay{0}, temperature{215};

ExceptionCode readLimits(const Word&, uint16_t* out, const RequestInfo&) {
    out[0] = limits[0];
    out[1] = limits[1];
    return NULL_EXCEPTION;
}
ExceptionCode writeLimits(const Word&, const uint16_t* in, const RequestInfo&) {
    if (in[0] > in[1]) return Modbus::ILLEGAL_DATA_VALUE;
    limits[0] = in[0];
    limits[1] = in[1];
    return NULL_EXCEPTION;
}
ExceptionCode readBlock(const Word& w, uint16_t* out, const RequestInfo& req) {
    if (!req.isSingle() || !req.isFirst() || !req.isLast()) return Modbus::SLAVE_DEVICE_FAILURE;
    for (unsigned i = 0; i < w.nbRegs; ++i) out[i] = w.startAddr + i;
    return NULL_EXCEPTION;
}

// A diagnostic string exposed as eight registers exercises float formatting
// in the actual callback, independently of the transport's hex dump.
ExceptionCode readDisplay(const Word& w, uint16_t* out, const RequestInfo&) {
    char text[17]{};
    const int n = snprintf(text, sizeof(text), "%.1f C", temperature.load() / 10.0);
    if (n < 0 || n >= int(sizeof(text))) return Modbus::SLAVE_DEVICE_FAILURE;
    for (unsigned i = 0; i < w.nbRegs; ++i)
        out[i] = (uint16_t(text[2 * i]) << 8) | uint8_t(text[2 * i + 1]);
    return NULL_EXCEPTION;
}

constexpr Word words[] = {
    {HOLDING_REGISTER, 3, mode},
    {HOLDING_REGISTER, 4, 2, readLimits, writeLimits},
    {HOLDING_REGISTER, 6, relay},
    {Modbus::INPUT_REGISTER, 0, temperature},
    {Modbus::INPUT_REGISTER, 1, 8, readDisplay},
    {Modbus::INPUT_REGISTER, 100, 125, readBlock},
};
static_assert(Modbus::isValidWordTable(words));
Modbus::Server server({&peer, &tcpServer}, words, 7);

void start_server() {
    TEST_ASSERT_EQUAL(ESP_OK, esp_netif_init());
    TEST_ASSERT_EQUAL(ESP_OK, masterUart.begin());
    TEST_ASSERT_EQUAL(ESP_OK, peerUart.begin());
    TEST_ASSERT_TRUE(listener.begin());
    TEST_ASSERT_TRUE(server.begin() == Modbus::Server::SUCCESS);
    TEST_ASSERT_TRUE(socketHal.begin());
    TEST_ASSERT_EQUAL(Client::SUCCESS, serialClient.begin());
    TEST_ASSERT_EQUAL(Client::SUCCESS, tcpClient.begin());
}

void write_on_rtu_read_on_tcp() {
    uint16_t values[] = {1, 15, 25, 2};
    uint16_t back[4]{};
    ExceptionCode exc;
    TEST_ASSERT_EQUAL(Client::SUCCESS, serialClient.write(7, HOLDING_REGISTER, 3, 4, values, &exc));
    TEST_ASSERT_EQUAL(NULL_EXCEPTION, exc);
    TEST_ASSERT_EQUAL(Client::SUCCESS, tcpClient.read(255, HOLDING_REGISTER, 3, 4, back, &exc));
    TEST_ASSERT_EQUAL(NULL_EXCEPTION, exc);
    TEST_ASSERT_EQUAL_UINT16_ARRAY(values, back, 4);
}

void reject_partial_word_before_any_write() {
    uint16_t partial[] = {9, 20};
    ExceptionCode exc;
    const auto previous = mode.load();
    TEST_ASSERT_EQUAL(Client::ERR_EXCEPTION, tcpClient.write(7, HOLDING_REGISTER, 3, 2, partial, &exc));
    TEST_ASSERT_EQUAL(Modbus::ILLEGAL_DATA_ADDRESS, exc);
    TEST_ASSERT_EQUAL(previous, mode.load());
}

void stop_after_rejected_limits() {
    uint16_t invalid[] = {3, 40, 20, 7};
    ExceptionCode exc;
    const auto previous = relay.load();
    TEST_ASSERT_EQUAL(Client::ERR_EXCEPTION, tcpClient.write(7, HOLDING_REGISTER, 3, 4, invalid, &exc));
    TEST_ASSERT_EQUAL(Modbus::ILLEGAL_DATA_VALUE, exc);
    TEST_ASSERT_EQUAL(3, mode.load());
    TEST_ASSERT_EQUAL(previous, relay.load());
}

void maximum_read_on_both_interfaces() {
    uint16_t values[125]{};
    ExceptionCode exc;
    for (auto* client : {&tcpClient, &serialClient}) {
        TEST_ASSERT_EQUAL(Client::SUCCESS, client->read(7, Modbus::INPUT_REGISTER, 100, 125, values, &exc));
        TEST_ASSERT_EQUAL(NULL_EXCEPTION, exc);
        for (int i = 0; i < 125; ++i) TEST_ASSERT_EQUAL(100 + i, values[i]);
    }
}

void formatted_read_leaves_stack_margin() {
    const uint16_t expected[8] = {0x3231, 0x2e35, 0x2043}; // "21.5 C"
    for (auto* client : {&tcpClient, &serialClient}) {
        ExceptionCode exc;
        uint16_t values[8]{};
        TEST_ASSERT_EQUAL(Client::SUCCESS, client->read(7, Modbus::INPUT_REGISTER, 1, 8, values, &exc));
        TEST_ASSERT_EQUAL(NULL_EXCEPTION, exc);
        TEST_ASSERT_EQUAL_UINT16_ARRAY(expected, values, 8);
    }
    const auto rtuFree = uxTaskGetStackHighWaterMark(peer.getRxTxTaskHandle());
    const auto tcpFree = uxTaskGetStackHighWaterMark(tcpServer.getRxTxTaskHandle());
    char message[100];
    snprintf(message, sizeof(message), "Word=%u bytes, unused stack RTU=%u TCP=%u",
             unsigned(sizeof(Word)), unsigned(rtuFree), unsigned(tcpFree));
    Modbus::Logger::waitQueueFlushed();
    TEST_MESSAGE(message);
#if CONFIG_IDF_TARGET_ESP32S3 && !defined(EZMODBUS_DEBUG)
    // An interrupt during float formatting can leave 960 bytes on the 4 KiB RTU stack.
    TEST_ASSERT_GREATER_OR_EQUAL(768, rtuFree);
#else
    TEST_ASSERT_GREATER_OR_EQUAL(1024, rtuFree);
#endif
    TEST_ASSERT_GREATER_OR_EQUAL(1024, tcpFree);
}
}

// Unity and the debug logger share USB serial. Finish pending lines before
// Unity prints each PASS marker so PlatformIO can count it.
void tearDown() { Modbus::Logger::waitQueueFlushed(); }

void setup() {
    Serial.begin(115200);
    UNITY_BEGIN();
    RUN_TEST(start_server);
    RUN_TEST(write_on_rtu_read_on_tcp);
    RUN_TEST(reject_partial_word_before_any_write);
    RUN_TEST(stop_after_rejected_limits);
    RUN_TEST(maximum_read_on_both_interfaces);
    RUN_TEST(formatted_read_leaves_stack_margin);
    UNITY_END();
}
void loop() { delay(1000); }
