#include <Arduino.h>
#include <unity.h>
#include <optional>
#include <EZModbus.h>

using Uart = ModbusHAL::UART;
using Rtu = ModbusInterface::RTU;

// The board console uses USB. UART0 is spare and needs no loopback wiring.
static Uart port(UART_NUM_0, 115200);
static std::optional<Rtu> first;
static Rtu second(port);

void test_duplicate_port_preserves_line() {
    Uart duplicate(UART_NUM_0, 9600, Uart::CONFIG_8E2);
    TEST_ASSERT_EQUAL(ESP_OK, port.begin());
    uint32_t before = 0, after = 0;
    TEST_ASSERT_EQUAL(ESP_OK, uart_get_baudrate(UART_NUM_0, &before));
    TEST_ASSERT_EQUAL(ESP_ERR_INVALID_STATE, duplicate.begin());
    TEST_ASSERT_EQUAL(ESP_OK, uart_get_baudrate(UART_NUM_0, &after));
    uart_parity_t parity{};
    TEST_ASSERT_EQUAL(ESP_OK, uart_get_parity(UART_NUM_0, &parity));
    TEST_ASSERT_EQUAL(ESP_OK, port.end());
    TEST_ASSERT_EQUAL_UINT32(before, after);
    TEST_ASSERT_EQUAL(UART_PARITY_DISABLE, parity);
    TEST_ASSERT_EQUAL(ESP_OK, duplicate.begin());
    TEST_ASSERT_EQUAL(ESP_OK, duplicate.end());
}

void test_corrected_format_does_not_override_invalid_port() {
    Uart corrected(UART_NUM_0, 115200, 0x00FF00FF);
    TEST_ASSERT_EQUAL(ESP_ERR_INVALID_ARG, corrected.begin());
    TEST_ASSERT_EQUAL(ESP_OK, corrected.setConfig(Uart::CONFIG_8N1));
    TEST_ASSERT_EQUAL(ESP_OK, corrected.begin());
    TEST_ASSERT_EQUAL(ESP_OK, corrected.end());
    Uart invalid(UART_NUM_MAX, 115200);
    TEST_ASSERT_EQUAL(ESP_OK, invalid.setConfig(Uart::CONFIG_8N1));
    TEST_ASSERT_EQUAL(ESP_ERR_INVALID_ARG, invalid.begin());
}

void test_end_requires_detached_rtu() {
    first.emplace(port);
    TEST_ASSERT_EQUAL(Rtu::ERR_INIT_FAILED, first->begin());
    TEST_ASSERT_EQUAL(ESP_OK, port.begin());
    TEST_ASSERT_EQUAL(Rtu::SUCCESS, first->begin());
    TEST_ASSERT_EQUAL(Rtu::SUCCESS, first->begin());
    TEST_ASSERT_EQUAL(ESP_ERR_INVALID_STATE, port.end());
    TEST_ASSERT_TRUE(uart_is_driver_installed(UART_NUM_0));
    first.reset();
    TEST_ASSERT_EQUAL(ESP_OK, port.end());
    TEST_ASSERT_FALSE(uart_is_driver_installed(UART_NUM_0));
    TEST_ASSERT_EQUAL(ESP_OK, port.end());
}

void test_one_consumer_per_uart() {
    TEST_ASSERT_EQUAL(ESP_OK, port.begin());
    first.emplace(port);
    TEST_ASSERT_EQUAL(Rtu::SUCCESS, first->begin());
    TEST_ASSERT_EQUAL(Rtu::ERR_INIT_FAILED, second.begin());
    TEST_ASSERT_NULL(second.getRxTxTaskHandle());
    first.reset();
    TEST_ASSERT_EQUAL(Rtu::SUCCESS, second.begin());
}

#if CONFIG_SPIRAM
void test_external_task_storage_fails_cleanly() {
    using Tcp = ModbusInterface::TCP;
    using Hal = ModbusHAL::TCP;
    const auto size = std::max({sizeof(Rtu), sizeof(Tcp), sizeof(Hal)});
    void* memory = heap_caps_malloc(size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    TEST_ASSERT_NOT_NULL(memory);
    TEST_ASSERT_EQUAL(ESP_OK, port.begin());
    auto* rtu = new (memory) Rtu(port);
    const auto serial = rtu->begin();
    rtu->~Rtu();
    TEST_ASSERT_EQUAL(ESP_OK, port.end());

    esp_netif_init();
    auto* hal = new (memory) Hal();
    const bool listen = hal->beginServer(15020);
    const bool connect = hal->beginClient("127.0.0.1", 15020);
    hal->~Hal();
    static Hal local(15020);
    TEST_ASSERT_TRUE(local.begin());
    auto* tcp = new (memory) Tcp(local, Modbus::SERVER);
    const auto network = tcp->begin();
    tcp->~Tcp();
    local.stop();
    heap_caps_free(memory);
    TEST_ASSERT_EQUAL(Rtu::ERR_INIT_FAILED, serial);
    TEST_ASSERT_FALSE(listen);
    TEST_ASSERT_FALSE(connect);
    TEST_ASSERT_EQUAL(Tcp::ERR_INIT_FAILED, network);
}
#endif

void setup() {
    Serial.begin(115200);
    delay(1300);
    UNITY_BEGIN();
    RUN_TEST(test_duplicate_port_preserves_line);
    RUN_TEST(test_corrected_format_does_not_override_invalid_port);
#if CONFIG_SPIRAM
    RUN_TEST(test_external_task_storage_fails_cleanly);
#endif
    RUN_TEST(test_end_requires_detached_rtu);
    RUN_TEST(test_one_consumer_per_uart);
    UNITY_END();
}
void loop() { delay(1000); }
