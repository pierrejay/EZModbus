#include <Arduino.h>
#include <unity.h>
#include <EZModbus.h>
#include "../AsyncAnswer.hpp"
#include "test_params.h"
#include <utils/ModbusLogger.hpp>
#include "test_helpers.hpp"

// Give some time for the application logs to be printed before asserting
#ifdef EZMODBUS_DEBUG
    #define TEST_ASSERT_START() { Modbus::Logger::waitQueueFlushed(); }
#else
    #define TEST_ASSERT_START() { vTaskDelay(pdMS_TO_TICKS(50)); }
#endif

// Pin / port / baud definitions - overridable per-environment via build flags.
// Defaults target the Seeed XIAO ESP32-S3 loopback wiring; the *_lpuart env overrides
// MBT_* to put the server on the LP-UART (see platformio.ini).
#ifndef EZM_SERIAL
    #define EZM_SERIAL Serial1        // Client HardwareSerial instance (HP UART)
#endif
#ifndef EZM_RX
    #define EZM_RX D5
#endif
#ifndef EZM_TX
    #define EZM_TX D6
#endif
#ifndef MBT_UART_NUM
    #define MBT_UART_NUM UART_NUM_2   // Server IDF port (can be LP_UART_NUM_0)
#endif
#ifndef MBT_RX
    #define MBT_RX D7
#endif
#ifndef MBT_TX
    #define MBT_TX D8
#endif
#ifndef MBT_DE
    #define MBT_DE -1                 // Server DE pin (-1 = none); exercises soft DE on LP-UART
#endif

// UART configurations
#define UART_BUFFER_SIZE 512
#ifndef UART_BAUD_RATE
    #define UART_BAUD_RATE 921600
#endif

// EZModbus RTU client: use ArduinoConfig
ModbusHAL::UART::ArduinoConfig ezm_cfg = {
    .serial = EZM_SERIAL,
    .baud = UART_BAUD_RATE,
    .config = SERIAL_8N1,
    .rxPin = EZM_RX,
    .txPin = EZM_TX
};
ModbusHAL::UART ezm_uart(ezm_cfg);
ModbusInterface::RTU ezm(ezm_uart, Modbus::MASTER);
Modbus::Client client(ezm);

// EZModbus RTU server for testing: use IDFConfig
ModbusHAL::UART::IDFConfig mbt_cfg = {
    .uartNum = MBT_UART_NUM,
    .baud = UART_BAUD_RATE,
    .config = ModbusHAL::UART::CONFIG_8N1,
    .rxPin = MBT_RX,
    .txPin = MBT_TX,
    .dePin = MBT_DE
};
ModbusHAL::UART mbt_uart(mbt_cfg);
ModbusInterface::RTU mbt(mbt_uart, Modbus::SERVER);
// Capacity follows the register count (4 word types per address). Kept in sync so a smaller
// MBT_INIT_REG_COUNT (e.g. on RAM-constrained chips without PSRAM like the ESP32-C6) also shrinks
// this heap reservation - a hardcoded 10000 would OOM at static-init and hang before USB comes up.
Modbus::WordStore dynamicStore(MBT_INIT_REG_COUNT * 4);  // Heap-allocated store
Modbus::Server server(mbt, dynamicStore);
uint16_t serverDiscreteInputs[MBT_INIT_START_REG + MBT_INIT_REG_COUNT];
uint16_t serverCoils[MBT_INIT_START_REG + MBT_INIT_REG_COUNT];
uint16_t serverHoldingRegisters[MBT_INIT_START_REG + MBT_INIT_REG_COUNT];
uint16_t serverInputRegisters[MBT_INIT_START_REG + MBT_INIT_REG_COUNT];
Modbus::ReadWordHandler serverReadCallback = [](const Modbus::Word& word, uint16_t* outVals, const Modbus::RequestInfo&) -> Modbus::ExceptionCode {
    switch (word.type) {
        case Modbus::HOLDING_REGISTER:
            outVals[0] = serverHoldingRegisters[word.startAddr];
            return Modbus::NULL_EXCEPTION;
        case Modbus::INPUT_REGISTER:
            outVals[0] = serverInputRegisters[word.startAddr];
            return Modbus::NULL_EXCEPTION;
        case Modbus::COIL:
            outVals[0] = serverCoils[word.startAddr];
            return Modbus::NULL_EXCEPTION;
        case Modbus::DISCRETE_INPUT:
            outVals[0] = serverDiscreteInputs[word.startAddr];
            return Modbus::NULL_EXCEPTION;
        default:
            return Modbus::SLAVE_DEVICE_FAILURE;
    }
};
Modbus::WriteWordHandler serverWriteCallback = [](const Modbus::Word& word, const uint16_t* writeVals, const Modbus::RequestInfo&) -> Modbus::ExceptionCode {
    switch (word.type) {
        case Modbus::HOLDING_REGISTER:
            serverHoldingRegisters[word.startAddr] = writeVals[0];
            return Modbus::NULL_EXCEPTION;
        case Modbus::COIL:
            serverCoils[word.startAddr] = writeVals[0];
            return Modbus::NULL_EXCEPTION;
        default:
            return Modbus::SLAVE_DEVICE_FAILURE;
    }
};

// Tasks
TaskHandle_t modbusTestServerTaskHandle = NULL;
bool modbusTestServerTaskInitialized = false;

void flushSerialBuffer(HardwareSerial& port) {
    while (port.available()) {
        port.read();
    }
}

// Function to reset ModbusTestServer registers
void resetModbusTestServerRegisters() {
    for (int i = MBT_INIT_START_REG; i < MBT_INIT_START_REG + MBT_INIT_REG_COUNT; i++) {
        serverCoils[i] = MBT_INIT_COIL_VALUE(i);                           // Coils : all true
        serverDiscreteInputs[i] = MBT_INIT_DISCRETE_INPUT_VALUE(i);        // Discrete inputs : all true
        serverHoldingRegisters[i] = MBT_INIT_HOLDING_REGISTER_VALUE(i);    // Holding registers : 10 + their index
        serverInputRegisters[i] = MBT_INIT_INPUT_REGISTER_VALUE(i);        // Input registers : 20 + their index (arbitrary)
    }
}

// ModbusTestServer task
void ModbusTestServerTask(void* pvParameters) {
    // Initialize ModbusTestServer RTU server
    auto ifcInitRes = mbt.begin();
    if (ifcInitRes != ModbusInterface::IInterface::SUCCESS) {
        Modbus::Logger::logln("[ModbusTestServerTask] EZModbus RTU interface initialization failed");
        return;
    }
    Modbus::Logger::logln("[ModbusTestServerTask] EZModbus RTU interface initialized");
    
    // Configure registers for each type
    uint8_t regTypes[] = {
        Modbus::HOLDING_REGISTER,
        Modbus::INPUT_REGISTER,
        Modbus::COIL,
        Modbus::DISCRETE_INPUT
    };

    Modbus::Logger::logln("Adding words to ModbusTestServer...");
    uint32_t startTime = millis();    
    ssize_t freeHeapBefore = ESP.getFreeHeap();
    ssize_t freePsramBefore = ESP.getFreePsram(); // returns 0 on boards without PSRAM
    
    for (int i = MBT_INIT_START_REG; i < MBT_INIT_START_REG + MBT_INIT_REG_COUNT; i++) { // Insert in order
    // for (int i = MBT_INIT_START_REG + MBT_INIT_REG_COUNT - 1; i >= MBT_INIT_START_REG; i--) { //
        
        // Progress logging every 500 addresses to monitor for hangs
        if (i % 500 == 0) {
            Modbus::Logger::logf("Adding words for address %d/%d...\n", i, MBT_INIT_REG_COUNT);
        }
        
        for (uint8_t rt : regTypes) {
            const auto write = (rt == Modbus::HOLDING_REGISTER || rt == Modbus::COIL)
                ? serverWriteCallback : nullptr;
            const auto result = dynamicStore.add({static_cast<Modbus::RegisterType>(rt),
                static_cast<uint16_t>(i), 1, serverReadCallback, write});
            if (result != Modbus::Server::SUCCESS) {
                Modbus::Logger::logln(Modbus::Server::toString(result));
                vTaskDelete(nullptr);
                return;
            }
        }
    }
    uint32_t endTime = millis();
    ssize_t freeHeapAfter = ESP.getFreeHeap();
    ssize_t freePsramAfter = ESP.getFreePsram(); // returns 0 on boards without PSRAM
    ssize_t memoryUsed = freeHeapBefore - freeHeapAfter;
    ssize_t psramUsed = freePsramBefore - freePsramAfter;
    if (ESP.getPsramSize() > 0) {
        Modbus::Logger::logf("Added %d words in %d ms, consuming %zd bytes of heap and %zd bytes of PSRAM\n", MBT_INIT_REG_COUNT * 4, endTime - startTime, memoryUsed, psramUsed);
    } else {
        Modbus::Logger::logf("Added %d words in %d ms, consuming %zd bytes of heap\n", MBT_INIT_REG_COUNT * 4, endTime - startTime, memoryUsed);
    }

    // Initialize Modbus::Server application
    auto srvInitRes = server.begin();
    if (srvInitRes != Modbus::Server::SUCCESS) {
        Modbus::Logger::logln("[ModbusTestServerTask] EZModbus Server initialization failed");
        return;
    }
    Modbus::Logger::logln("[ModbusTestServerTask] EZModbus Server initialized");

    // Set initial values
    resetModbusTestServerRegisters();

    // Server polling is handled by interface callbacks - no explicit poll needed
    while (true) {
        modbusTestServerTaskInitialized = true;
        vTaskDelay(pdMS_TO_TICKS(1));
    }
}

void setUp() {
    // Clear both RX buffers before each test
    vTaskDelay(pdMS_TO_TICKS(10));
    TEST_ASSERT_EQUAL(ESP_OK, ezm_uart.flush_input());
    TEST_ASSERT_EQUAL(ESP_OK, mbt_uart.flush_input());
    vTaskDelay(pdMS_TO_TICKS(10));

    // Reset ModbusTestServer registers
    resetModbusTestServerRegisters();
}

void tearDown() {
    Modbus::Logger::waitQueueFlushed(); // Queued test logs first: they'd cut Unity's result line
    Serial.flush(); // Make sure all Unity logs are printed
}

// === Generation of read tests ===
#define X(Name, ReadSingle, ReadMulti, Addr, Expect, FC) \
void test_read_##Name##_sync() { \
    Modbus::Logger::logln(); \
    Modbus::Logger::logln("TEST_READ_" #Name "_SYNC - CASE 1: SYNCHRONOUS READ W/ HELPER (NOW USING sendRequest)"); \
    Modbus::Frame request_case1 = { \
        .type = Modbus::REQUEST, \
        .fc = FC, \
        .slaveId = TEST_SLAVE_ID, \
        .regAddress = Addr, \
        .regCount = 1, \
        .data = {}, \
        .exceptionCode = Modbus::NULL_EXCEPTION \
    }; \
    Modbus::Frame response_case1; \
    auto result_case1 = client.sendRequest(request_case1, response_case1); \
    TEST_ASSERT_START(); \
    TEST_ASSERT_EQUAL(Modbus::Client::SUCCESS, result_case1); \
    TEST_ASSERT_EQUAL(Modbus::NULL_EXCEPTION, response_case1.exceptionCode); \
    TEST_ASSERT_EQUAL(FC, response_case1.fc); \
    uint16_t readValue_case1; \
    if (FC == Modbus::READ_COILS || FC == Modbus::READ_DISCRETE_INPUTS) { \
        auto coilValues = response_case1.getCoils(); \
        TEST_ASSERT_FALSE(coilValues.empty()); \
        readValue_case1 = coilValues[0]; \
    } else { \
        auto regValues = response_case1.getRegisters(); \
        TEST_ASSERT_FALSE(regValues.empty()); \
        readValue_case1 = regValues[0]; \
    } \
    TEST_ASSERT_EQUAL(Expect(Addr), readValue_case1); \
    \
    Modbus::Logger::logln("TEST_READ_" #Name "_SYNC - CASE 2: SYNCHRONOUS READ W/O HELPER"); \
    Modbus::Frame request = { \
        .type = Modbus::REQUEST, \
        .fc = FC, \
        .slaveId = TEST_SLAVE_ID, \
        .regAddress = Addr, \
        .regCount = 1, \
        .data = {}, \
        .exceptionCode = Modbus::NULL_EXCEPTION \
    }; \
    Modbus::Frame response; \
    auto result = client.sendRequest(request, response); \
    \
    TEST_ASSERT_START(); \
    TEST_ASSERT_EQUAL(Modbus::Client::SUCCESS, result); \
    TEST_ASSERT_EQUAL(FC, response.fc); \
    TEST_ASSERT_EQUAL(TEST_SLAVE_ID, response.slaveId); \
    uint16_t readValue; \
    if (FC == Modbus::READ_COILS || FC == Modbus::READ_DISCRETE_INPUTS) { \
        auto coilValues = response.getCoils(); \
        TEST_ASSERT_FALSE(coilValues.empty()); \
        readValue = coilValues[0]; \
    } else { \
        auto regValues = response.getRegisters(); \
        TEST_ASSERT_FALSE(regValues.empty()); \
        readValue = regValues[0]; \
    } \
    TEST_ASSERT_EQUAL(Expect(Addr), readValue); \
} \
\
void test_read_##Name##_async() { \
    AsyncAnswer answer_case1; \
    \
    Modbus::Logger::logln(); \
    Modbus::Logger::logln("TEST_READ_" #Name "_ASYNC - CASE 1: ASYNCHRONOUS READ W/ HELPER (NOW USING sendRequest)"); \
    Modbus::Frame request_case1 = { \
        .type = Modbus::REQUEST, \
        .fc = FC, \
        .slaveId = TEST_SLAVE_ID, \
        .regAddress = Addr, \
        .regCount = 1, \
        .data = {}, \
        .exceptionCode = Modbus::NULL_EXCEPTION \
    }; \
    Modbus::Frame response_case1; \
    auto result_case1 = answer_case1.start(client, request_case1, response_case1); \
    while (answer_case1 == Modbus::Client::PENDING) { \
        vTaskDelay(pdMS_TO_TICKS(1)); \
    } \
    TEST_ASSERT_START(); \
    TEST_ASSERT_EQUAL(Modbus::Client::SUCCESS, result_case1); \
    TEST_ASSERT_EQUAL(Modbus::Client::SUCCESS, answer_case1); \
    TEST_ASSERT_EQUAL(Modbus::NULL_EXCEPTION, response_case1.exceptionCode); \
    TEST_ASSERT_EQUAL(FC, response_case1.fc); \
    TEST_ASSERT_EQUAL(Expect(Addr), response_case1.data[0]); \
    \
    AsyncAnswer answer; \
    \
    Modbus::Logger::logln(); \
    Modbus::Logger::logln("TEST_READ_" #Name "_ASYNC - CASE 2: ASYNCHRONOUS READ W/O HELPER"); \
    Modbus::Frame request = { \
        .type = Modbus::REQUEST, \
        .fc = FC, \
        .slaveId = TEST_SLAVE_ID, \
        .regAddress = Addr, \
        .regCount = 1, \
        .data = {}, \
        .exceptionCode = Modbus::NULL_EXCEPTION \
    }; \
    Modbus::Frame response; \
    auto result = answer.start(client, request, response); \
    /* Attente de fin de transfert */ \
    while (answer == Modbus::Client::PENDING) { \
        vTaskDelay(pdMS_TO_TICKS(1)); \
    } \
    \
    TEST_ASSERT_START(); \
    TEST_ASSERT_EQUAL(Modbus::Client::SUCCESS, result); \
    TEST_ASSERT_EQUAL(Modbus::Client::SUCCESS, answer); \
    TEST_ASSERT_EQUAL(FC, response.fc); \
    TEST_ASSERT_EQUAL(TEST_SLAVE_ID, response.slaveId); \
    TEST_ASSERT_EQUAL(Expect(Addr), response.data[0]); \
} \
\
void test_read_multiple_##Name() { \
    Modbus::Logger::logln(); \
    Modbus::Logger::logln("TEST_READ_MULTIPLE_" #Name " - CASE 1: READ MULTIPLE W/ HELPER (NOW USING sendRequest)"); \
    Modbus::Frame request_case1 = { \
        .type = Modbus::REQUEST, \
        .fc = FC, \
        .slaveId = TEST_SLAVE_ID, \
        .regAddress = MULTI_START_ADDR, \
        .regCount = MULTI_COUNT, \
        .data = {}, \
        .exceptionCode = Modbus::NULL_EXCEPTION \
    }; \
    Modbus::Frame response_case1; \
    auto result_case1 = client.sendRequest(request_case1, response_case1); \
    TEST_ASSERT_START(); \
    TEST_ASSERT_EQUAL(Modbus::Client::SUCCESS, result_case1); \
    TEST_ASSERT_EQUAL(Modbus::NULL_EXCEPTION, response_case1.exceptionCode); \
    TEST_ASSERT_EQUAL(FC, response_case1.fc); \
    TEST_ASSERT_EQUAL(MULTI_COUNT, response_case1.regCount); \
    if (FC == Modbus::READ_COILS || FC == Modbus::READ_DISCRETE_INPUTS) { \
        auto coilValues = response_case1.getCoils(); \
        TEST_ASSERT_EQUAL(MULTI_COUNT, coilValues.size()); \
        for (int i = 0; i < MULTI_COUNT; ++i) { \
            TEST_ASSERT_EQUAL(Expect(MULTI_START_ADDR + i), coilValues[i]); \
        } \
    } else { \
        TEST_ASSERT_EQUAL(MULTI_COUNT, response_case1.regCount); \
        for (int i = 0; i < MULTI_COUNT; ++i) { \
            TEST_ASSERT_EQUAL(Expect(MULTI_START_ADDR + i), response_case1.data[i]); \
        } \
    } \
    \
    Modbus::Logger::logln(); \
    Modbus::Logger::logln("TEST_READ_MULTIPLE_" #Name " - CASE 2: READ MULTIPLE W/O HELPER"); \
    Modbus::Frame request = { \
        .type = Modbus::REQUEST, \
        .fc = FC, \
        .slaveId = TEST_SLAVE_ID, \
        .regAddress = MULTI_START_ADDR, \
        .regCount = MULTI_COUNT, \
        .data = {}, \
        .exceptionCode = Modbus::NULL_EXCEPTION \
    }; \
    Modbus::Frame response; \
    auto result = client.sendRequest(request, response); \
    \
    TEST_ASSERT_START(); \
    TEST_ASSERT_EQUAL(Modbus::Client::SUCCESS, result); \
    TEST_ASSERT_EQUAL(FC, response.fc); \
    TEST_ASSERT_EQUAL(TEST_SLAVE_ID, response.slaveId); \
    \
    Modbus::Logger::logf("TEST_READ_MULTIPLE_%s - CASE 3: FC = %s\n", #Name, Modbus::toString(response.fc)); \
    TEST_ASSERT_EQUAL(MULTI_COUNT, response.regCount); \
    if (FC == Modbus::READ_COILS || FC == Modbus::READ_DISCRETE_INPUTS) { \
        auto coilValues = response.getCoils(); \
        TEST_ASSERT_EQUAL(MULTI_COUNT, coilValues.size()); \
        for (int i = 0; i < MULTI_COUNT; ++i) { \
            TEST_ASSERT_EQUAL(Expect(MULTI_START_ADDR + i), coilValues[i]); \
        } \
    } else { \
        for (int i = 0; i < MULTI_COUNT; ++i) { \
            TEST_ASSERT_EQUAL(Expect(MULTI_START_ADDR + i), response.data[i]); \
        } \
    } \
} \
\
void test_read_multiple_##Name##_async() { \
    AsyncAnswer answer_case1; \
    \
    Modbus::Logger::logln(); \
    Modbus::Logger::logln("TEST_READ_MULTIPLE_" #Name "_ASYNC - CASE 1: READ MULTIPLE W/ HELPER (NOW USING sendRequest)"); \
    Modbus::Frame request_case1 = { \
        .type = Modbus::REQUEST, \
        .fc = FC, \
        .slaveId = TEST_SLAVE_ID, \
        .regAddress = MULTI_START_ADDR, \
        .regCount = MULTI_COUNT, \
        .data = {}, \
        .exceptionCode = Modbus::NULL_EXCEPTION \
    }; \
    Modbus::Frame response_case1; \
    auto result_case1 = answer_case1.start(client, request_case1, response_case1); \
    while (answer_case1 == Modbus::Client::PENDING) { \
        vTaskDelay(pdMS_TO_TICKS(1)); \
    } \
    TEST_ASSERT_START(); \
    TEST_ASSERT_EQUAL(Modbus::Client::SUCCESS, result_case1); \
    TEST_ASSERT_EQUAL(Modbus::Client::SUCCESS, answer_case1); \
    TEST_ASSERT_EQUAL(Modbus::NULL_EXCEPTION, response_case1.exceptionCode); \
    TEST_ASSERT_EQUAL(FC, response_case1.fc); \
    TEST_ASSERT_EQUAL(MULTI_COUNT, response_case1.regCount); \
    if (FC == Modbus::READ_COILS || FC == Modbus::READ_DISCRETE_INPUTS) { \
        auto coilValues = response_case1.getCoils(); \
        TEST_ASSERT_EQUAL(MULTI_COUNT, coilValues.size()); \
        for (int i = 0; i < MULTI_COUNT; ++i) { \
            TEST_ASSERT_EQUAL(Expect(MULTI_START_ADDR + i), coilValues[i]); \
        } \
    } else { \
        TEST_ASSERT_EQUAL(MULTI_COUNT, response_case1.regCount); \
        for (int i = 0; i < MULTI_COUNT; ++i) { \
            TEST_ASSERT_EQUAL(Expect(MULTI_START_ADDR + i), response_case1.data[i]); \
        } \
    } \
    \
    AsyncAnswer answer; \
    \
    Modbus::Logger::logln(); \
    Modbus::Logger::logln("TEST_READ_MULTIPLE_" #Name "_ASYNC - CASE 2: READ MULTIPLE W/O HELPER"); \
    Modbus::Frame request = { \
        .type = Modbus::REQUEST, \
        .fc = FC, \
        .slaveId = TEST_SLAVE_ID, \
        .regAddress = MULTI_START_ADDR, \
        .regCount = MULTI_COUNT, \
        .data = {}, \
        .exceptionCode = Modbus::NULL_EXCEPTION \
    }; \
    Modbus::Frame response; \
    auto result = answer.start(client, request, response); \
    /* Attente de fin de transfert */ \
    while (answer == Modbus::Client::PENDING) { \
        vTaskDelay(pdMS_TO_TICKS(1)); \
    } \
    \
    TEST_ASSERT_START(); \
    TEST_ASSERT_EQUAL(Modbus::Client::SUCCESS, result); \
    TEST_ASSERT_EQUAL(Modbus::Client::SUCCESS, answer); \
    TEST_ASSERT_EQUAL(FC, response.fc); \
    TEST_ASSERT_EQUAL(TEST_SLAVE_ID, response.slaveId); \
    TEST_ASSERT_EQUAL(MULTI_COUNT, response.regCount); \
    \
    if (FC == Modbus::READ_COILS || FC == Modbus::READ_DISCRETE_INPUTS) { \
        auto coilValues = response.getCoils(); \
        TEST_ASSERT_EQUAL(MULTI_COUNT, coilValues.size()); \
        for (int i = 0; i < MULTI_COUNT; ++i) { \
            TEST_ASSERT_EQUAL(Expect(MULTI_START_ADDR + i), coilValues[i]); \
        } \
    } else { \
        for (int i = 0; i < MULTI_COUNT; ++i) { \
            TEST_ASSERT_EQUAL(Expect(MULTI_START_ADDR + i), response.data[i]); \
        } \
    } \
} \
\
void test_read_max_##Name() { \
    uint16_t maxCount; \
    if (FC == Modbus::READ_COILS || FC == Modbus::READ_DISCRETE_INPUTS) { \
        maxCount = Modbus::MAX_COILS_READ; \
    } else { \
        maxCount = Modbus::MAX_REGISTERS_READ; \
    } \
    Modbus::Logger::logln(); \
    Modbus::Logger::logln("TEST_READ_MAX_" #Name " - CASE 1: READ MAX W/ HELPER (NOW USING sendRequest)"); \
    Modbus::Frame request_case1 = { \
        .type = Modbus::REQUEST, \
        .fc = FC, \
        .slaveId = TEST_SLAVE_ID, \
        .regAddress = MULTI_START_ADDR, \
        .regCount = maxCount, \
        .data = {}, \
        .exceptionCode = Modbus::NULL_EXCEPTION \
    }; \
    Modbus::Frame response_case1; \
    auto result_case1 = client.sendRequest(request_case1, response_case1); \
    TEST_ASSERT_START(); \
    TEST_ASSERT_EQUAL(Modbus::Client::SUCCESS, result_case1); \
    TEST_ASSERT_EQUAL(Modbus::NULL_EXCEPTION, response_case1.exceptionCode); \
    TEST_ASSERT_EQUAL(FC, response_case1.fc); \
    TEST_ASSERT_EQUAL(maxCount, response_case1.regCount); \
    if (FC == Modbus::READ_COILS || FC == Modbus::READ_DISCRETE_INPUTS) { \
        auto coilValues = response_case1.getCoils(); \
        TEST_ASSERT_EQUAL(maxCount, coilValues.size()); \
        for (int i = 0; i < maxCount; ++i) { \
            TEST_ASSERT_EQUAL(Expect(MULTI_START_ADDR + i), coilValues[i]); \
        } \
    } else { \
        for (int i = 0; i < maxCount; ++i) { \
            TEST_ASSERT_EQUAL(Expect(MULTI_START_ADDR + i), response_case1.data[i]); \
        } \
    } \
    \
}

// Generation of read tests
READ_TESTS
#undef X

// === Generation of write tests ===
#define X(Name, WriteSingle, WriteMulti, Addr, TestValue, SingleFC, MultiFC) \
void test_write_##Name##_sync() { \
    int32_t writeResult_case1; \
    Modbus::Logger::logln(); \
    Modbus::Logger::logln("TEST_WRITE_" #Name "_SYNC - CASE 1: SYNCHRONOUS WRITE W/ HELPER (NOW USING sendRequest)"); \
    Modbus::Frame request_case1 = { \
        .type = Modbus::REQUEST, \
        .fc = SingleFC, \
        .slaveId = TEST_SLAVE_ID, \
        .regAddress = Addr, \
        .regCount = 1, \
        .data = (SingleFC == Modbus::WRITE_COIL) ? \
                Modbus::packCoils({(TestValue) != 0}) : \
                Modbus::packRegisters({(uint16_t)TestValue}), \
        .exceptionCode = Modbus::NULL_EXCEPTION \
    }; \
    Modbus::Frame response_case1; \
    auto result_case1 = client.sendRequest(request_case1, response_case1); \
    TEST_ASSERT_START(); \
    TEST_ASSERT_EQUAL(Modbus::Client::SUCCESS, result_case1); \
    if (result_case1 == Modbus::Client::SUCCESS && response_case1.exceptionCode == Modbus::NULL_EXCEPTION) { \
        writeResult_case1 = 1; \
        TEST_ASSERT_EQUAL(SingleFC, response_case1.fc); \
        TEST_ASSERT_EQUAL(Addr, response_case1.regAddress); \
    } else if (response_case1.exceptionCode != Modbus::NULL_EXCEPTION) { \
        writeResult_case1 = -response_case1.exceptionCode; \
    } else { \
        writeResult_case1 = 0; \
    } \
    TEST_ASSERT_EQUAL(1, writeResult_case1); \
    \
    /* Check that the value has been written by reading it */ \
    int32_t readValue; \
    Modbus::Frame readRequest_case1 = { \
        .type = Modbus::REQUEST, \
        .slaveId = TEST_SLAVE_ID, \
        .regAddress = Addr, \
        .regCount = 1, \
        .exceptionCode = Modbus::NULL_EXCEPTION \
    }; \
    if (SingleFC == Modbus::WRITE_COIL) { \
        readRequest_case1.fc = Modbus::READ_COILS; \
    } else { \
        readRequest_case1.fc = Modbus::READ_HOLDING_REGISTERS; \
    } \
    Modbus::Frame readResponse_case1; \
    auto readOpResult_case1 = client.sendRequest(readRequest_case1, readResponse_case1); \
    TEST_ASSERT_START(); \
    TEST_ASSERT_EQUAL(Modbus::Client::SUCCESS, readOpResult_case1); \
    TEST_ASSERT_EQUAL(Modbus::NULL_EXCEPTION, readResponse_case1.exceptionCode); \
    readValue = readResponse_case1.data[0]; \
    TEST_ASSERT_EQUAL(TestValue, readValue); \
    \
    /* Reset ModbusTestServer registers before next case */ \
    resetModbusTestServerRegisters(); \
    Modbus::Logger::logln(); \
    Modbus::Logger::logln("TEST_WRITE_" #Name "_SYNC - CASE 2: SYNCHRONOUS WRITE W/O HELPER"); \
    Modbus::Frame request = { \
        .type = Modbus::REQUEST, \
        .fc = SingleFC, \
        .slaveId = TEST_SLAVE_ID, \
        .regAddress = Addr, \
        .regCount = 1, \
        .data = (SingleFC == Modbus::WRITE_COIL) ? \
                Modbus::packCoils({(TestValue) != 0}) : \
                Modbus::packRegisters({(uint16_t)TestValue}), \
        .exceptionCode = Modbus::NULL_EXCEPTION \
    }; \
    Modbus::Frame response; \
    auto result = client.sendRequest(request, response); \
    \
    TEST_ASSERT_START(); \
    TEST_ASSERT_EQUAL(Modbus::Client::SUCCESS, result); \
    TEST_ASSERT_EQUAL(SingleFC, response.fc); \
    TEST_ASSERT_EQUAL(TEST_SLAVE_ID, response.slaveId); \
    TEST_ASSERT_EQUAL(Addr, response.regAddress); \
    \
    /* Check that the value has been written by reading it */ \
    if (SingleFC == Modbus::WRITE_COIL) { \
        Modbus::Frame readReq = {.type = Modbus::REQUEST, .fc = Modbus::READ_COILS, .slaveId = TEST_SLAVE_ID, .regAddress = Addr, .regCount = 1}; \
        Modbus::Frame readResp; \
        result = client.sendRequest(readReq, readResp); \
        if (result == Modbus::Client::SUCCESS && readResp.exceptionCode == Modbus::NULL_EXCEPTION) readValue = readResp.data[0]; \
    } else { \
        Modbus::Frame readReq = {.type = Modbus::REQUEST, .fc = Modbus::READ_HOLDING_REGISTERS, .slaveId = TEST_SLAVE_ID, .regAddress = Addr, .regCount = 1}; \
        Modbus::Frame readResp; \
        result = client.sendRequest(readReq, readResp); \
        if (result == Modbus::Client::SUCCESS && readResp.exceptionCode == Modbus::NULL_EXCEPTION) readValue = readResp.data[0]; \
    } \
    TEST_ASSERT_START(); \
    TEST_ASSERT_EQUAL(Modbus::Client::SUCCESS, result); \
    TEST_ASSERT_EQUAL(TestValue, readValue); \
} \
\
void test_write_##Name##_async() { \
    int32_t writeResult_case1; \
    AsyncAnswer answer_case1; \
    \
    Modbus::Logger::logln(); \
    Modbus::Logger::logln("TEST_WRITE_" #Name "_ASYNC - CASE 1: ASYNCHRONOUS WRITE W/ HELPER (NOW USING sendRequest)"); \
    Modbus::Frame request_case1 = { \
        .type = Modbus::REQUEST, \
        .fc = SingleFC, \
        .slaveId = TEST_SLAVE_ID, \
        .regAddress = Addr, \
        .regCount = 1, \
        .data = (SingleFC == Modbus::WRITE_COIL) ? \
                Modbus::packCoils({(TestValue) != 0}) : \
                Modbus::packRegisters({(uint16_t)TestValue}), \
        .exceptionCode = Modbus::NULL_EXCEPTION \
    }; \
    Modbus::Frame response_case1; \
    auto result_case1 = answer_case1.start(client, request_case1, response_case1); \
    while (answer_case1 == Modbus::Client::PENDING) { \
        vTaskDelay(pdMS_TO_TICKS(1)); \
    } \
    TEST_ASSERT_START(); \
    TEST_ASSERT_EQUAL(Modbus::Client::SUCCESS, result_case1); \
    TEST_ASSERT_EQUAL(Modbus::Client::SUCCESS, answer_case1); \
    if (result_case1 == Modbus::Client::SUCCESS && response_case1.exceptionCode == Modbus::NULL_EXCEPTION) { \
        writeResult_case1 = 1; \
        TEST_ASSERT_EQUAL(SingleFC, response_case1.fc); \
        TEST_ASSERT_EQUAL(Addr, response_case1.regAddress); \
    } else if (response_case1.exceptionCode != Modbus::NULL_EXCEPTION) { \
        writeResult_case1 = -response_case1.exceptionCode; \
    } else { \
        writeResult_case1 = 0; \
    } \
    TEST_ASSERT_EQUAL(1, writeResult_case1); \
    \
    /* Check that the value has been written by reading it */ \
    int32_t readValue; \
    Modbus::Frame readRequest_case1 = { \
        .type = Modbus::REQUEST, \
        .slaveId = TEST_SLAVE_ID, \
        .regAddress = Addr, \
        .regCount = 1, \
        .exceptionCode = Modbus::NULL_EXCEPTION \
    }; \
    if (SingleFC == Modbus::WRITE_COIL) { \
        readRequest_case1.fc = Modbus::READ_COILS; \
    } else { \
        readRequest_case1.fc = Modbus::READ_HOLDING_REGISTERS; \
    } \
    Modbus::Frame readResponse_case1; \
    auto readOpResult_case1 = client.sendRequest(readRequest_case1, readResponse_case1); \
    TEST_ASSERT_START(); \
    TEST_ASSERT_EQUAL(Modbus::Client::SUCCESS, readOpResult_case1); \
    TEST_ASSERT_EQUAL(Modbus::NULL_EXCEPTION, readResponse_case1.exceptionCode); \
    readValue = readResponse_case1.data[0]; \
    TEST_ASSERT_EQUAL(TestValue, readValue); \
    \
    /* Reset ModbusTestServer registers before next case */ \
    resetModbusTestServerRegisters(); \
    \
    AsyncAnswer answer; \
    \
    Modbus::Logger::logln(); \
    Modbus::Logger::logln("TEST_WRITE_" #Name "_ASYNC - CASE 2: ASYNCHRONOUS WRITE W/O HELPER"); \
    Modbus::Frame request = { \
        .type = Modbus::REQUEST, \
        .fc = SingleFC, \
        .slaveId = TEST_SLAVE_ID, \
        .regAddress = Addr, \
        .regCount = 1, \
        .data = (SingleFC == Modbus::WRITE_COIL) ? \
                Modbus::packCoils({(TestValue) != 0}) : \
                Modbus::packRegisters({(uint16_t)TestValue}), \
        .exceptionCode = Modbus::NULL_EXCEPTION \
    }; \
    Modbus::Frame response; \
    auto result = answer.start(client, request, response); \
    /* Attente de fin de transfert */ \
    while (answer == Modbus::Client::PENDING) { \
        vTaskDelay(pdMS_TO_TICKS(1)); \
    } \
    \
    TEST_ASSERT_START(); \
    TEST_ASSERT_EQUAL(Modbus::Client::SUCCESS, result); \
    TEST_ASSERT_EQUAL(Modbus::Client::SUCCESS, answer); \
    TEST_ASSERT_EQUAL(SingleFC, response.fc); \
    TEST_ASSERT_EQUAL(TEST_SLAVE_ID, response.slaveId); \
    TEST_ASSERT_EQUAL(Addr, response.regAddress); \
    \
    /* Check that the value has been written by reading it */ \
    if (SingleFC == Modbus::WRITE_COIL) { \
        Modbus::Frame readReq = {.type = Modbus::REQUEST, .fc = Modbus::READ_COILS, .slaveId = TEST_SLAVE_ID, .regAddress = Addr, .regCount = 1}; \
        Modbus::Frame readResp; \
        result = client.sendRequest(readReq, readResp); \
        if (result == Modbus::Client::SUCCESS && readResp.exceptionCode == Modbus::NULL_EXCEPTION) { \
            auto coilValues = readResp.getCoils(); \
            TEST_ASSERT_EQUAL(1, coilValues.size()); \
            readValue = coilValues[0]; \
        } \
        TEST_ASSERT_START(); \
        TEST_ASSERT_EQUAL(TestValue, readValue); \
    } else { \
        Modbus::Frame readReq = {.type = Modbus::REQUEST, .fc = Modbus::READ_HOLDING_REGISTERS, .slaveId = TEST_SLAVE_ID, .regAddress = Addr, .regCount = 1}; \
        Modbus::Frame readResp; \
        result = client.sendRequest(readReq, readResp); \
        if (result == Modbus::Client::SUCCESS && readResp.exceptionCode == Modbus::NULL_EXCEPTION) { \
            TEST_ASSERT_EQUAL(1, readResp.regCount); \
            readValue = readResp.data[0]; \
        } \
        TEST_ASSERT_START(); \
        TEST_ASSERT_EQUAL(TestValue, readValue); \
    } \
} \
\
void test_write_multiple_##Name() { \
    int32_t writeResult_case1; \
    Modbus::Logger::logln(); \
    Modbus::Logger::logln("TEST_WRITE_MULTIPLE_" #Name " - CASE 1: WRITE MULTIPLE W/ HELPER (NOW USING sendRequest)"); \
    std::vector<uint16_t> values_case1; \
    values_case1.reserve(MULTI_COUNT); \
    for (int i = 0; i < MULTI_COUNT; i++) { \
        values_case1.push_back(TestValue); \
    } \
    Modbus::Frame request_case1 = { \
        .type = Modbus::REQUEST, \
        .fc = MultiFC, \
        .slaveId = TEST_SLAVE_ID, \
        .regAddress = MULTI_START_ADDR, \
        .regCount = MULTI_COUNT, \
        .data = (MultiFC == Modbus::WRITE_MULTIPLE_COILS) ? Modbus::packCoils(values_case1) : Modbus::packRegisters(values_case1), \
        .exceptionCode = Modbus::NULL_EXCEPTION \
    }; \
    Modbus::Frame response_case1; \
    auto result_case1 = client.sendRequest(request_case1, response_case1); \
    TEST_ASSERT_START(); \
    TEST_ASSERT_EQUAL(Modbus::Client::SUCCESS, result_case1); \
    if (result_case1 == Modbus::Client::SUCCESS && response_case1.exceptionCode == Modbus::NULL_EXCEPTION) { \
        writeResult_case1 = 1; \
        TEST_ASSERT_EQUAL(MultiFC, response_case1.fc); \
        TEST_ASSERT_EQUAL(MULTI_START_ADDR, response_case1.regAddress); \
        TEST_ASSERT_EQUAL(MULTI_COUNT, response_case1.regCount); \
    } else if (response_case1.exceptionCode != Modbus::NULL_EXCEPTION) { \
        writeResult_case1 = -response_case1.exceptionCode; \
    } else { \
        writeResult_case1 = 0; \
    } \
    TEST_ASSERT_EQUAL(1, writeResult_case1); \
    \
    /* Check that the values have been written by reading them */ \
    std::vector<int32_t> readValues; \
    Modbus::Frame readRequest_case1 = { \
        .type = Modbus::REQUEST, \
        .slaveId = TEST_SLAVE_ID, \
        .regAddress = MULTI_START_ADDR, \
        .regCount = MULTI_COUNT, \
        .exceptionCode = Modbus::NULL_EXCEPTION \
    }; \
    if (MultiFC == Modbus::WRITE_MULTIPLE_COILS) { \
        readRequest_case1.fc = Modbus::READ_COILS; \
    } else { \
        readRequest_case1.fc = Modbus::READ_HOLDING_REGISTERS; \
    } \
    Modbus::Frame readResponse_case1; \
    auto readOpResult_case1 = client.sendRequest(readRequest_case1, readResponse_case1); \
    TEST_ASSERT_START(); \
    TEST_ASSERT_EQUAL(Modbus::Client::SUCCESS, readOpResult_case1); \
    TEST_ASSERT_EQUAL(Modbus::NULL_EXCEPTION, readResponse_case1.exceptionCode); \
    TEST_ASSERT_EQUAL(MULTI_COUNT, readResponse_case1.regCount); \
    readValues.resize(readResponse_case1.data.size()); \
    for (size_t i = 0; i < readResponse_case1.data.size(); ++i) readValues[i] = readResponse_case1.data[i]; \
    for (int i = 0; i < MULTI_COUNT; i++) { \
        TEST_ASSERT_EQUAL(TestValue, readValues[i]); \
    } \
    \
    /* Reset ModbusTestServer registers before next case */ \
    resetModbusTestServerRegisters(); \
    Modbus::Logger::logln(); \
    Modbus::Logger::logln("TEST_WRITE_MULTIPLE_" #Name " - CASE 2: WRITE MULTIPLE W/O HELPER"); \
    Modbus::Frame request = { \
        .type = Modbus::REQUEST, \
        .fc = MultiFC, \
        .slaveId = TEST_SLAVE_ID, \
        .regAddress = MULTI_START_ADDR, \
        .regCount = MULTI_COUNT, \
        .data = (MultiFC == Modbus::WRITE_MULTIPLE_COILS) ? Modbus::packCoils(values_case1) : Modbus::packRegisters(values_case1), \
        .exceptionCode = Modbus::NULL_EXCEPTION \
    }; \
    Modbus::Frame response; \
    auto result = client.sendRequest(request, response); \
    \
    TEST_ASSERT_START(); \
    TEST_ASSERT_EQUAL(Modbus::Client::SUCCESS, result); \
    TEST_ASSERT_EQUAL(MultiFC, response.fc); \
    TEST_ASSERT_EQUAL(TEST_SLAVE_ID, response.slaveId); \
    TEST_ASSERT_EQUAL(MULTI_START_ADDR, response.regAddress); \
    TEST_ASSERT_EQUAL(MULTI_COUNT, response.regCount); \
    \
    /* Check that the values have been written by reading them */ \
    if (MultiFC == Modbus::WRITE_MULTIPLE_COILS) { \
        Modbus::Frame readReq = {.type = Modbus::REQUEST, .fc = Modbus::READ_COILS, .slaveId = TEST_SLAVE_ID, .regAddress = MULTI_START_ADDR, .regCount = MULTI_COUNT}; \
        Modbus::Frame readResp; \
        result = client.sendRequest(readReq, readResp); \
        if (result == Modbus::Client::SUCCESS && readResp.exceptionCode == Modbus::NULL_EXCEPTION) { \
            auto coilValues = readResp.getCoils(); \
            TEST_ASSERT_EQUAL(MULTI_COUNT, coilValues.size()); \
            readValues.resize(coilValues.size()); \
            for(size_t i=0; i<coilValues.size(); ++i) readValues[i] = coilValues[i]; \
        } \
        TEST_ASSERT_START(); \
        TEST_ASSERT_EQUAL(MULTI_COUNT, readValues.size()); \
        for (int i = 0; i < MULTI_COUNT; i++) { \
            TEST_ASSERT_EQUAL(TestValue, readValues[i]); \
        } \
    } else { \
        Modbus::Frame readReq = {.type = Modbus::REQUEST, .fc = Modbus::READ_HOLDING_REGISTERS, .slaveId = TEST_SLAVE_ID, .regAddress = MULTI_START_ADDR, .regCount = MULTI_COUNT}; \
        Modbus::Frame readResp; \
        result = client.sendRequest(readReq, readResp); \
        if (result == Modbus::Client::SUCCESS && readResp.exceptionCode == Modbus::NULL_EXCEPTION) { \
            TEST_ASSERT_EQUAL(MULTI_COUNT, readResp.regCount); \
            readValues.resize(readResp.regCount); \
            for(size_t i=0; i<readResp.regCount; ++i) readValues[i] = readResp.data[i]; \
        } \
        TEST_ASSERT_START(); \
        TEST_ASSERT_EQUAL(MULTI_COUNT, readValues.size()); \
        for (int i = 0; i < MULTI_COUNT; i++) { \
            TEST_ASSERT_EQUAL(TestValue, readValues[i]); \
        } \
    } \
} \
\
void test_write_multiple_##Name##_async() { \
    int32_t writeResult_case1; \
    AsyncAnswer answer_case1; \
    \
    Modbus::Logger::logln(); \
    Modbus::Logger::logln("TEST_WRITE_MULTIPLE_" #Name "_ASYNC - CASE 1: WRITE MULTIPLE W/ HELPER (NOW USING sendRequest)"); \
    std::vector<uint16_t> values_case1; \
    values_case1.reserve(MULTI_COUNT); \
    for (int i = 0; i < MULTI_COUNT; i++) { \
        values_case1.push_back(TestValue); \
    } \
    Modbus::Frame request_case1 = { \
        .type = Modbus::REQUEST, \
        .fc = MultiFC, \
        .slaveId = TEST_SLAVE_ID, \
        .regAddress = MULTI_START_ADDR, \
        .regCount = MULTI_COUNT, \
        .data = (MultiFC == Modbus::WRITE_MULTIPLE_COILS) ? Modbus::packCoils(values_case1) : Modbus::packRegisters(values_case1), \
        .exceptionCode = Modbus::NULL_EXCEPTION \
    }; \
    Modbus::Frame response_case1; \
    auto result_case1 = answer_case1.start(client, request_case1, response_case1); \
    while (answer_case1 == Modbus::Client::PENDING) { \
        vTaskDelay(pdMS_TO_TICKS(1)); \
    } \
    TEST_ASSERT_START(); \
    TEST_ASSERT_EQUAL(Modbus::Client::SUCCESS, result_case1); \
    TEST_ASSERT_EQUAL(Modbus::Client::SUCCESS, answer_case1); \
    if (result_case1 == Modbus::Client::SUCCESS && response_case1.exceptionCode == Modbus::NULL_EXCEPTION) { \
        writeResult_case1 = 1; \
        TEST_ASSERT_EQUAL(MultiFC, response_case1.fc); \
        TEST_ASSERT_EQUAL(MULTI_START_ADDR, response_case1.regAddress); \
        TEST_ASSERT_EQUAL(MULTI_COUNT, response_case1.regCount); \
    } else if (response_case1.exceptionCode != Modbus::NULL_EXCEPTION) { \
        writeResult_case1 = -response_case1.exceptionCode; \
    } else { \
        writeResult_case1 = 0; \
    } \
    TEST_ASSERT_EQUAL(1, writeResult_case1); \
    \
    /* Check that the values have been written by reading them */ \
    std::vector<int32_t> readValues; \
    Modbus::Frame readRequest_case1 = { \
        .type = Modbus::REQUEST, \
        .slaveId = TEST_SLAVE_ID, \
        .regAddress = MULTI_START_ADDR, \
        .regCount = MULTI_COUNT, \
        .exceptionCode = Modbus::NULL_EXCEPTION \
    }; \
    if (MultiFC == Modbus::WRITE_MULTIPLE_COILS) { \
        readRequest_case1.fc = Modbus::READ_COILS; \
    } else { \
        readRequest_case1.fc = Modbus::READ_HOLDING_REGISTERS; \
    } \
    Modbus::Frame readResponse_case1; \
    auto readOpResult_case1 = client.sendRequest(readRequest_case1, readResponse_case1); \
    TEST_ASSERT_START(); \
    TEST_ASSERT_EQUAL(Modbus::Client::SUCCESS, readOpResult_case1); \
    TEST_ASSERT_EQUAL(Modbus::NULL_EXCEPTION, readResponse_case1.exceptionCode); \
    TEST_ASSERT_EQUAL(MULTI_COUNT, readResponse_case1.regCount); \
    readValues.resize(readResponse_case1.data.size()); \
    for (size_t i = 0; i < readResponse_case1.data.size(); ++i) readValues[i] = readResponse_case1.data[i]; \
    for (int i = 0; i < MULTI_COUNT; i++) { \
        TEST_ASSERT_EQUAL(TestValue, readValues[i]); \
    } \
    \
    /* Reset ModbusTestServer registers before next case */ \
    resetModbusTestServerRegisters(); \
    \
    AsyncAnswer answer; \
    \
    Modbus::Logger::logln(); \
    Modbus::Logger::logln("TEST_WRITE_MULTIPLE_" #Name "_ASYNC - CASE 2: WRITE MULTIPLE W/O HELPER"); \
    Modbus::Frame request = { \
        .type = Modbus::REQUEST, \
        .fc = MultiFC, \
        .slaveId = TEST_SLAVE_ID, \
        .regAddress = MULTI_START_ADDR, \
        .regCount = MULTI_COUNT, \
        .data = (MultiFC == Modbus::WRITE_MULTIPLE_COILS) ? Modbus::packCoils(values_case1) : Modbus::packRegisters(values_case1), \
        .exceptionCode = Modbus::NULL_EXCEPTION \
    }; \
    Modbus::Frame response; \
    auto result = answer.start(client, request, response); \
    /* Attente de fin de transfert */ \
    while (answer == Modbus::Client::PENDING) { \
        vTaskDelay(pdMS_TO_TICKS(1)); \
    } \
    \
    TEST_ASSERT_START(); \
    TEST_ASSERT_EQUAL(Modbus::Client::SUCCESS, result); \
    TEST_ASSERT_EQUAL(Modbus::Client::SUCCESS, answer); \
    TEST_ASSERT_EQUAL(MultiFC, response.fc); \
    TEST_ASSERT_EQUAL(TEST_SLAVE_ID, response.slaveId); \
    TEST_ASSERT_EQUAL(MULTI_START_ADDR, response.regAddress); \
    TEST_ASSERT_EQUAL(MULTI_COUNT, response.regCount); \
    \
    /* Check that the values have been written by reading them */ \
    if (MultiFC == Modbus::WRITE_MULTIPLE_COILS) { \
        Modbus::Frame readReq = {.type = Modbus::REQUEST, .fc = Modbus::READ_COILS, .slaveId = TEST_SLAVE_ID, .regAddress = MULTI_START_ADDR, .regCount = MULTI_COUNT}; \
        Modbus::Frame readResp; \
        result = client.sendRequest(readReq, readResp); \
        if (result == Modbus::Client::SUCCESS && readResp.exceptionCode == Modbus::NULL_EXCEPTION) { \
            auto coilValues = readResp.getCoils(); \
            TEST_ASSERT_EQUAL(MULTI_COUNT, coilValues.size()); \
            readValues.resize(coilValues.size()); \
            for(size_t i=0; i<coilValues.size(); ++i) readValues[i] = coilValues[i]; \
        } \
        TEST_ASSERT_START(); \
        TEST_ASSERT_EQUAL(MULTI_COUNT, readValues.size()); \
        for (int i = 0; i < MULTI_COUNT; i++) { \
            TEST_ASSERT_EQUAL(TestValue, readValues[i]); \
        } \
    } else { \
        Modbus::Frame readReq = {.type = Modbus::REQUEST, .fc = Modbus::READ_HOLDING_REGISTERS, .slaveId = TEST_SLAVE_ID, .regAddress = MULTI_START_ADDR, .regCount = MULTI_COUNT}; \
        Modbus::Frame readResp; \
        result = client.sendRequest(readReq, readResp); \
        if (result == Modbus::Client::SUCCESS && readResp.exceptionCode == Modbus::NULL_EXCEPTION) { \
            TEST_ASSERT_EQUAL(MULTI_COUNT, readResp.regCount); \
            readValues.resize(readResp.regCount); \
            for(size_t i=0; i<readResp.regCount; ++i) readValues[i] = readResp.data[i]; \
        } \
        TEST_ASSERT_START(); \
        TEST_ASSERT_EQUAL(MULTI_COUNT, readValues.size()); \
        for (int i = 0; i < MULTI_COUNT; i++) { \
            TEST_ASSERT_EQUAL(TestValue, readValues[i]); \
        } \
    } \
} \
\
void test_write_max_##Name() { \
    int32_t writeResult_case1; \
    Modbus::Logger::logln(); \
    Modbus::Logger::logln("TEST_WRITE_MAX_" #Name " - CASE 1: WRITE MAX REGISTERS W/ HELPER (NOW USING sendRequest)"); \
    std::vector<uint16_t> values_case1; \
    uint16_t maxCount; \
    if (MultiFC == Modbus::WRITE_MULTIPLE_COILS) { \
        maxCount = Modbus::MAX_COILS_WRITE; \
        values_case1.reserve(Modbus::MAX_COILS_WRITE); \
        for (int i = 0; i < Modbus::MAX_COILS_WRITE; i++) { \
            values_case1.push_back(TestValue); \
        } \
    } else { \
        maxCount = Modbus::MAX_REGISTERS_WRITE; \
        values_case1.reserve(Modbus::MAX_REGISTERS_WRITE); \
        for (int i = 0; i < Modbus::MAX_REGISTERS_WRITE; i++) { \
            values_case1.push_back(TestValue); \
        } \
    } \
    Modbus::Frame request_case1 = { \
        .type = Modbus::REQUEST, \
        .fc = MultiFC, \
        .slaveId = TEST_SLAVE_ID, \
        .regAddress = MULTI_START_ADDR, \
        .regCount = maxCount, \
        .data = (MultiFC == Modbus::WRITE_MULTIPLE_COILS) ? Modbus::packCoils(values_case1) : Modbus::packRegisters(values_case1), \
        .exceptionCode = Modbus::NULL_EXCEPTION \
    }; \
    Modbus::Frame response_case1; \
    auto result_case1 = client.sendRequest(request_case1, response_case1); \
    TEST_ASSERT_START(); \
    TEST_ASSERT_EQUAL(Modbus::Client::SUCCESS, result_case1); \
    if (result_case1 == Modbus::Client::SUCCESS && response_case1.exceptionCode == Modbus::NULL_EXCEPTION) { \
        writeResult_case1 = 1; \
        TEST_ASSERT_EQUAL(MultiFC, response_case1.fc); \
        TEST_ASSERT_EQUAL(MULTI_START_ADDR, response_case1.regAddress); \
        TEST_ASSERT_EQUAL(maxCount, response_case1.regCount); \
    } else if (response_case1.exceptionCode != Modbus::NULL_EXCEPTION) { \
        writeResult_case1 = -response_case1.exceptionCode; \
    } else { \
        writeResult_case1 = 0; \
    } \
    TEST_ASSERT_EQUAL(1, writeResult_case1); \
    \
    /* Note: Original test_write_max did not have a read-back check. */ \
}

// Generation of write tests
WRITE_TESTS
#undef X

void test_request_timeout() {
    Modbus::Logger::logln();
    Modbus::Logger::logln("TEST_REQUEST_TIMEOUT - CASE 1: TIMEOUT ON READ REQUEST");
    
    // Temporarily disable the Modbus test server's RX task processing new requests.
    TaskHandle_t serverRxTaskHandle = mbt.getRxTxTaskHandle(); // Updated to use new method name
    vTaskSuspend(serverRxTaskHandle);
    vTaskDelay(pdMS_TO_TICKS(100)); // Give time for suspension to take effect

    // Try to read a register
    AsyncAnswer answer;
    Modbus::Frame readRequest = {
        .type = Modbus::REQUEST,
        .fc = Modbus::READ_HOLDING_REGISTERS,
        .slaveId = TEST_SLAVE_ID,
        .regAddress = 0,
        .regCount = 1,
        .exceptionCode = Modbus::NULL_EXCEPTION
    };
    Modbus::Frame readResponse; // Will not be filled
    auto result = answer.start(client, readRequest, readResponse);

    TEST_ASSERT_START();
    TEST_ASSERT_EQUAL(Modbus::Client::SUCCESS, result); // The send itself should succeed (request queued)

    // Wait a bit more than the default timeout
    uint32_t startTime = Modbus::TIME_MS();
    // client.getRequestTimeoutMs() would be better if available, using Modbus::Client::DEFAULT_REQUEST_TIMEOUT_MS as fallback
    uint32_t timeoutDuration = Modbus::Client::DEFAULT_REQUEST_TIMEOUT_MS;
    while (Modbus::TIME_MS() - startTime < timeoutDuration + 100) {
        vTaskDelay(pdMS_TO_TICKS(1));
        if (answer == Modbus::Client::ERR_TIMEOUT) break;
        // client.poll(); // Client poll is now internal via its own task. User doesn't call it.
        // EZMODBUS_DELAY_MS(1); // Not needed, vTaskDelay handles delay
    }
    
    TEST_ASSERT_START();
    TEST_ASSERT_EQUAL(Modbus::Client::ERR_TIMEOUT, answer);
    
    // Reactivate the client's RX task
    TEST_ASSERT_EQUAL(ESP_OK, mbt_uart.flush_input());
    vTaskResume(serverRxTaskHandle);
    vTaskDelay(pdMS_TO_TICKS(100)); // Allow client's RX task to run
    
    Modbus::Logger::logln();
    Modbus::Logger::logln("TEST_REQUEST_TIMEOUT - CASE 2: TIMEOUT ON WRITE REQUEST (SYNC)");
    
    // Temporarily disable the client's RX task again
    vTaskSuspend(serverRxTaskHandle);
    vTaskDelay(pdMS_TO_TICKS(100));
    
    // Try to write a register (synchronous call, so client.sendRequest will block)
    // int32_t writeOpResult; // From old helper, not directly applicable
    Modbus::Frame writeRequest = {
        .type = Modbus::REQUEST,
        .fc = Modbus::WRITE_REGISTER,
        .slaveId = TEST_SLAVE_ID,
        .regAddress = 0,
        .regCount = 1,
        .data = {42},
        .exceptionCode = Modbus::NULL_EXCEPTION
    };
    Modbus::Frame writeResponse;
    result = client.sendRequest(writeRequest, writeResponse);

    TEST_ASSERT_START();
    TEST_ASSERT_EQUAL(Modbus::Client::ERR_TIMEOUT, result);

    Modbus::Logger::logln();
    Modbus::Logger::logln("TEST_REQUEST_TIMEOUT - CASE 2: TIMEOUT ON WRITE REQUEST (ASYNC)");

     result = answer.start(client, writeRequest, writeResponse);

    TEST_ASSERT_START();
    TEST_ASSERT_EQUAL(Modbus::Client::SUCCESS, result); // Send initiated

    startTime = Modbus::TIME_MS();
    while (Modbus::TIME_MS() - startTime < timeoutDuration + 100) {
        vTaskDelay(pdMS_TO_TICKS(1));
        if (answer == Modbus::Client::ERR_TIMEOUT) break;
    }
    TEST_ASSERT_EQUAL(Modbus::Client::ERR_TIMEOUT, answer);


    // Reactivate the client's RX task
    TEST_ASSERT_EQUAL(ESP_OK, mbt_uart.flush_input());
    vTaskResume(serverRxTaskHandle);
    vTaskDelay(pdMS_TO_TICKS(100));
    
    // Wait for the server to be ready if any pending operations due to client being unresponsive
    // This delay might be important if the server tried to send something the client missed.
    vTaskDelay(pdMS_TO_TICKS(Modbus::Client::DEFAULT_REQUEST_TIMEOUT_MS + 200));
}

void test_modbus_exceptions() {
    Modbus::Logger::logln();
    Modbus::Logger::logln("TEST_MODBUS_EXCEPTIONS - CASE 1: READ EXCEPTION (ILLEGAL DATA ADDRESS)");
    
    // Reading out of bounds (addr >= MBT_INIT_REG_COUNT)
    // int32_t value; // Not used directly for assertion
    Modbus::Frame readRequest = {
        .type = Modbus::REQUEST,
        .fc = Modbus::READ_HOLDING_REGISTERS,
        .slaveId = TEST_SLAVE_ID,
        .regAddress = MBT_INIT_REG_COUNT,  // First invalid address
        .regCount = 1,
        .exceptionCode = Modbus::NULL_EXCEPTION
    };
    Modbus::Frame readResponse;
    auto result = client.sendRequest(readRequest, readResponse);
    
    TEST_ASSERT_START();
    TEST_ASSERT_EQUAL(Modbus::Client::SUCCESS, result); // Communication success
    TEST_ASSERT_EQUAL(Modbus::READ_HOLDING_REGISTERS, readResponse.fc); // FC should indicate exception
    TEST_ASSERT_EQUAL(Modbus::ILLEGAL_DATA_ADDRESS, readResponse.exceptionCode);
    
    Modbus::Logger::logln();
    Modbus::Logger::logln("TEST_MODBUS_EXCEPTIONS - CASE 2: WRITE EXCEPTION (ILLEGAL DATA ADDRESS)");
    
    // Writing out of bounds
    // int32_t writeOpResult; // Not used directly for assertion
     Modbus::Frame writeRequest = {
        .type = Modbus::REQUEST,
        .fc = Modbus::WRITE_REGISTER, // Assuming single register write for this test
        .slaveId = TEST_SLAVE_ID,
        .regAddress = MBT_INIT_REG_COUNT,
        .regCount = 1,
        .data = {42},
        .exceptionCode = Modbus::NULL_EXCEPTION
    };
    Modbus::Frame writeResponse;
    result = client.sendRequest(writeRequest, writeResponse);
    
    TEST_ASSERT_START();
    TEST_ASSERT_EQUAL(Modbus::Client::SUCCESS, result); // Communication success
    TEST_ASSERT_EQUAL(Modbus::WRITE_REGISTER, writeResponse.fc); // FC should indicate exception
    TEST_ASSERT_EQUAL(Modbus::ILLEGAL_DATA_ADDRESS, writeResponse.exceptionCode);
}

void test_invalid_parameters() {
    Modbus::Logger::logln();
    Modbus::Logger::logln("TEST_INVALID_PARAMETERS - CASE 1: READ COILS WITH COUNT > MAX_COILS_READ");
    
    // std::vector<int32_t> values; // Not filled on error with sendRequest
    Modbus::Frame readCoilsRequest = {
        .type = Modbus::REQUEST,
        .fc = Modbus::READ_COILS,
        .slaveId = TEST_SLAVE_ID,
        .regAddress = 0,
        .regCount = Modbus::MAX_COILS_READ + 1, // Exceeds the max limit
        .exceptionCode = Modbus::NULL_EXCEPTION
    };
    Modbus::Frame readCoilsResponse; // Will not be properly filled
    auto result = client.sendRequest(readCoilsRequest, readCoilsResponse);
    
    TEST_ASSERT_START();
    TEST_ASSERT_EQUAL(Modbus::Client::ERR_INVALID_FRAME, result);
    
    Modbus::Logger::logln();
    Modbus::Logger::logln("TEST_INVALID_PARAMETERS - CASE 2: WRITE COILS WITH COUNT > MAX_COILS_WRITE");
    
    std::vector<uint16_t> writeCoilInputValues(Modbus::MAX_COILS_WRITE + 1, 1);  // Too many values
    // int32_t writeResult; // Not filled on error with sendRequest
    Modbus::Frame writeCoilsRequest = {
        .type = Modbus::REQUEST,
        .fc = Modbus::WRITE_MULTIPLE_COILS,
        .slaveId = TEST_SLAVE_ID,
        .regAddress = 0,
        .regCount = Modbus::MAX_COILS_WRITE + 1, // regCount should match data vector size for this check
        .data = Modbus::packCoils(writeCoilInputValues), 
        .exceptionCode = Modbus::NULL_EXCEPTION
    };
    Modbus::Frame writeCoilsResponse; // Will not be properly filled
    result = client.sendRequest(writeCoilsRequest, writeCoilsResponse);
    
    TEST_ASSERT_START();
    TEST_ASSERT_EQUAL(Modbus::Client::ERR_INVALID_FRAME, result);
    
    Modbus::Logger::logln();
    Modbus::Logger::logln("TEST_INVALID_PARAMETERS - CASE 3: READ REGISTERS WITH COUNT > MAX_REGISTERS_READ");
    
    Modbus::Frame readRegsRequest = {
        .type = Modbus::REQUEST,
        .fc = Modbus::READ_HOLDING_REGISTERS, // Could be any register read FC
        .slaveId = TEST_SLAVE_ID,
        .regAddress = 0,
        .regCount = Modbus::MAX_REGISTERS_READ + 1, // Exceeds the max limit
        .exceptionCode = Modbus::NULL_EXCEPTION
    };
    Modbus::Frame readRegsResponse; // Will not be properly filled
    result = client.sendRequest(readRegsRequest, readRegsResponse);
    
    TEST_ASSERT_START();
    TEST_ASSERT_EQUAL(Modbus::Client::ERR_INVALID_FRAME, result);
    
    Modbus::Logger::logln();
    Modbus::Logger::logln("TEST_INVALID_PARAMETERS - CASE 4: WRITE REGISTERS WITH COUNT > MAX_REGISTERS_WRITE");
    
    std::vector<uint16_t> writeRegInputValues(Modbus::MAX_REGISTERS_WRITE + 1, 42);  // Too many values
    Modbus::Frame writeRegsRequest = {
        .type = Modbus::REQUEST,
        .fc = Modbus::WRITE_MULTIPLE_REGISTERS,
        .slaveId = TEST_SLAVE_ID,
        .regAddress = 0,
        .regCount = Modbus::MAX_REGISTERS_WRITE + 1, // regCount should match data vector size
        .data = Modbus::packRegisters(writeRegInputValues),
        .exceptionCode = Modbus::NULL_EXCEPTION
    };
    Modbus::Frame writeRegsResponse; // Will not be properly filled
    result = client.sendRequest(writeRegsRequest, writeRegsResponse);
    
    TEST_ASSERT_START();
    TEST_ASSERT_EQUAL(Modbus::Client::ERR_INVALID_FRAME, result);
}

void test_broadcast_read_rejected() {
    Modbus::Logger::logln();
    Modbus::Logger::logln("TEST_BROADCAST_READ_REJECTED - CASE 1: SYNC BROADCAST READ W/ HELPER (NOW sendRequest)");
    
    // Try to read in broadcast (not allowed by Modbus spec)
    // int32_t value; // Not filled
    Modbus::Frame broadcastReadRequest = {
        .type = Modbus::REQUEST,
        .fc = Modbus::READ_HOLDING_REGISTERS,
        .slaveId = BROADCAST_SLAVE_ID,  // Broadcast address
        .regAddress = BROADCAST_START_ADDR,
        .regCount = 1,
        .exceptionCode = Modbus::NULL_EXCEPTION
    };
    Modbus::Frame broadcastReadResponse;
    auto result = client.sendRequest(broadcastReadRequest, broadcastReadResponse);
    
    TEST_ASSERT_START();
    TEST_ASSERT_EQUAL(Modbus::Client::ERR_INVALID_FRAME, result); // Should be caught by client before sending
    
    Modbus::Logger::logln();
    Modbus::Logger::logln("TEST_BROADCAST_READ_REJECTED - CASE 2: SYNC BROADCAST READ W/O HELPER");
    
    // Also check with a raw request
    Modbus::Frame request = {
        .type = Modbus::REQUEST,
        .fc = Modbus::READ_HOLDING_REGISTERS,
        .slaveId = BROADCAST_SLAVE_ID,
        .regAddress = BROADCAST_START_ADDR,
        .regCount = 1,
        .data = {},
        .exceptionCode = Modbus::NULL_EXCEPTION
    };
    Modbus::Frame response;
    result = client.sendRequest(request, response);
    
    TEST_ASSERT_START();
    TEST_ASSERT_EQUAL(Modbus::Client::ERR_INVALID_FRAME, result);
}

void test_broadcast() {
    Modbus::Logger::logln();
    Modbus::Logger::logln("TEST_BROADCAST - CASE 1: SYNC BROADCAST WRITE W/ HELPER (NOW sendRequest)");
    
    // Test of broadcast write
    Modbus::Frame broadcastWriteRequest = {
        .type = Modbus::REQUEST,
        .fc = Modbus::WRITE_REGISTER,
        .slaveId = BROADCAST_SLAVE_ID,
        .regAddress = BROADCAST_START_ADDR,
        .regCount = 1,
        .data = Modbus::packRegisters({42}),
        .exceptionCode = Modbus::NULL_EXCEPTION
    };
    Modbus::Frame broadcastWriteResponse;
    auto result = client.sendRequest(broadcastWriteRequest, broadcastWriteResponse);
    
    TEST_ASSERT_START();
    TEST_ASSERT_EQUAL(Modbus::Client::SUCCESS, result);

    vTaskDelay(pdMS_TO_TICKS(500));
    
    // Check that the value has been written on the server
    int32_t readValue;
    Modbus::Frame readCheckRequest = {
        .type = Modbus::REQUEST,
        .fc = Modbus::READ_HOLDING_REGISTERS,
        .slaveId = TEST_SLAVE_ID,
        .regAddress = BROADCAST_START_ADDR,
        .regCount = 1,
        .exceptionCode = Modbus::NULL_EXCEPTION
    };
    Modbus::Frame readCheckResponse;
    result = client.sendRequest(readCheckRequest, readCheckResponse);
    
    TEST_ASSERT_START();
    TEST_ASSERT_EQUAL(Modbus::Client::SUCCESS, result);
    TEST_ASSERT_EQUAL(Modbus::NULL_EXCEPTION, readCheckResponse.exceptionCode);
    
    if (broadcastWriteRequest.fc == Modbus::WRITE_COIL) {
        auto coilValues = readCheckResponse.getCoils();
        TEST_ASSERT_FALSE(coilValues.empty());
        readValue = coilValues[0];
    } else {
        auto regValues = readCheckResponse.getRegisters();
        TEST_ASSERT_FALSE(regValues.empty());
        readValue = regValues[0];
    }
    TEST_ASSERT_EQUAL(42, readValue);
    
    Modbus::Logger::logln();
    Modbus::Logger::logln("TEST_BROADCAST - CASE 2: ASYNC BROADCAST WRITE W/ HELPER");
    
    AsyncAnswer answer;
    broadcastWriteRequest.data = Modbus::packRegisters({43});
    result = answer.start(client, broadcastWriteRequest, broadcastWriteResponse);
    
    TEST_ASSERT_START();
    TEST_ASSERT_EQUAL(Modbus::Client::SUCCESS, result);
    TEST_ASSERT_EQUAL(Modbus::Client::SUCCESS, answer.wait());

    vTaskDelay(pdMS_TO_TICKS(500));
    
    result = client.sendRequest(readCheckRequest, readCheckResponse);
    
    TEST_ASSERT_START();
    TEST_ASSERT_EQUAL(Modbus::Client::SUCCESS, result);
    TEST_ASSERT_EQUAL(Modbus::NULL_EXCEPTION, readCheckResponse.exceptionCode);
    
    if (broadcastWriteRequest.fc == Modbus::WRITE_COIL) {
        auto coilValues = readCheckResponse.getCoils();
        TEST_ASSERT_FALSE(coilValues.empty());
        readValue = coilValues[0];
    } else {
        auto regValues = readCheckResponse.getRegisters();
        TEST_ASSERT_FALSE(regValues.empty());
        readValue = regValues[0];
    }
    TEST_ASSERT_EQUAL(43, readValue);
    
    Modbus::Logger::logln();
    Modbus::Logger::logln("TEST_BROADCAST - CASE 3: ASYNC BROADCAST WRITE W/O HELPER");
    
    Modbus::Frame request = {
        .type = Modbus::REQUEST,
        .fc = Modbus::WRITE_REGISTER,
        .slaveId = BROADCAST_SLAVE_ID,
        .regAddress = BROADCAST_START_ADDR,
        .regCount = 1,
        .data = Modbus::packRegisters({44}),
        .exceptionCode = Modbus::NULL_EXCEPTION
    };
    Modbus::Frame response;
    result = answer.start(client, request, response);
    
    TEST_ASSERT_START();
    TEST_ASSERT_EQUAL(Modbus::Client::SUCCESS, result);
    TEST_ASSERT_EQUAL(Modbus::Client::SUCCESS, answer.wait());

    vTaskDelay(pdMS_TO_TICKS(500));
    
    result = client.sendRequest(readCheckRequest, readCheckResponse);
    
    TEST_ASSERT_START();
    TEST_ASSERT_EQUAL(Modbus::Client::SUCCESS, result);
    TEST_ASSERT_EQUAL(Modbus::NULL_EXCEPTION, readCheckResponse.exceptionCode);
    
    if (request.fc == Modbus::WRITE_COIL) {
        auto coilValues = readCheckResponse.getCoils();
        TEST_ASSERT_FALSE(coilValues.empty());
        readValue = coilValues[0];
    } else {
        auto regValues = readCheckResponse.getRegisters();
        TEST_ASSERT_FALSE(regValues.empty());
        readValue = regValues[0];
    }
    TEST_ASSERT_EQUAL(44, readValue);
}


// TEST_CONCURRENT_CALLS DATA STRUCTURES & TASKS
// Two tasks (one per core when there are two) send a synchronous request at the same time: the
// client has a single request slot, so one gets SUCCESS and the other ERR_BUSY.

struct SyncData {
    SemaphoreHandle_t startSignal;
    SemaphoreHandle_t resultsMutex;
    SemaphoreHandle_t doneSignal;  // Counting: given once by each task
    int nextSlot;                  // Next result slot to claim (per task, not per core)
    Modbus::Client::Result results[2];
};

static void concurrentTask(void* pv) {
    auto sd = static_cast<SyncData*>(pv);
    xSemaphoreTake(sd->startSignal, portMAX_DELAY);

    Modbus::Frame req {
        .type         = Modbus::REQUEST,
        .fc           = Modbus::READ_HOLDING_REGISTERS,
        .slaveId      = TEST_SLAVE_ID,
        .regAddress   = READ_HOLDING_ADDR,
        .regCount     = 1,
        .data         = {},
        .exceptionCode= Modbus::NULL_EXCEPTION
    };
    Modbus::Frame resp;
    auto result = client.sendRequest(req, resp);

    xSemaphoreTake(sd->resultsMutex, portMAX_DELAY);
    sd->results[sd->nextSlot++] = result;
    xSemaphoreGive(sd->resultsMutex);
    xSemaphoreGive(sd->doneSignal);
    vTaskDelete(NULL);
}

void test_concurrent_calls() {
    Modbus::Logger::logln();
    Modbus::Logger::logln("TEST_CONCURRENT_CALLS: 2 SYNCHRONIZED CALLS, ONE GETS ERR_BUSY");

    static SyncData sync = {};
    sync.startSignal  = xSemaphoreCreateCounting(2, 0);
    sync.resultsMutex = xSemaphoreCreateMutex();
    sync.doneSignal   = xSemaphoreCreateCounting(2, 0);
    sync.nextSlot     = 0;
    sync.results[0]   = Modbus::Client::PENDING;
    sync.results[1]   = Modbus::Client::PENDING;
    TEST_ASSERT_NOT_NULL(sync.startSignal);
    TEST_ASSERT_NOT_NULL(sync.resultsMutex);
    TEST_ASSERT_NOT_NULL(sync.doneSignal);

    const BaseType_t secondCore = (portNUM_PROCESSORS > 1) ? 1 : 0;
    int started = 0;
    started += xTaskCreatePinnedToCore(concurrentTask, "Task0", 4096, &sync, 5, nullptr, 0) == pdPASS;
    started += xTaskCreatePinnedToCore(concurrentTask, "Task1", 4096, &sync, 5, nullptr, secondCore) == pdPASS;
    vTaskDelay(pdMS_TO_TICKS(100)); // Both tasks waiting for the start signal

    for (int i = 0; i < started; i++) xSemaphoreGive(sync.startSignal);
    int done = 0;
    for (int i = 0; i < started; i++) {
        done += xSemaphoreTake(sync.doneSignal, pdMS_TO_TICKS(3 * Modbus::Client::DEFAULT_REQUEST_TIMEOUT_MS)) == pdTRUE;
    }
    Modbus::Logger::logf("Results: %s / %s\n", Modbus::Client::toString(sync.results[0]),
                         Modbus::Client::toString(sync.results[1]));

    TEST_ASSERT_START();
    TEST_ASSERT_EQUAL_MESSAGE(2, started, "concurrent task creation failed");
    TEST_ASSERT_EQUAL_MESSAGE(2, done, "concurrent task didn't return");
    bool oneEach = (sync.results[0] == Modbus::Client::SUCCESS && sync.results[1] == Modbus::Client::ERR_BUSY) ||
                   (sync.results[0] == Modbus::Client::ERR_BUSY && sync.results[1] == Modbus::Client::SUCCESS);
    TEST_ASSERT_TRUE_MESSAGE(oneEach, "expected one SUCCESS and one ERR_BUSY");

    vSemaphoreDelete(sync.startSignal);
    vSemaphoreDelete(sync.resultsMutex);
    vSemaphoreDelete(sync.doneSignal);
    vTaskDelay(pdMS_TO_TICKS(50));
}

// Queue B while A waits for a silent server. Only A should time out.
Modbus::Client secondClient(ezm);

void test_second_request_waits_for_timeout() {
    Modbus::Logger::logln();
    Modbus::Logger::logln("TEST_SECOND_REQUEST_WAITS_FOR_TIMEOUT");

    static bool secondReady = false;
    if (!secondReady) secondReady = secondClient.begin() == Modbus::Client::SUCCESS;

    Modbus::Frame reqA = { .type = Modbus::REQUEST, .fc = Modbus::READ_HOLDING_REGISTERS, .slaveId = 99, // Silent
                           .regAddress = 0, .regCount = 1, .data = {}, .exceptionCode = Modbus::NULL_EXCEPTION };
    Modbus::Frame respA;
    AsyncAnswer answerA;
    const auto startA = answerA.start(client, reqA, respA);
    vTaskDelay(pdMS_TO_TICKS(50)); // A sent, waiting for its response

    Modbus::Frame reqB = { .type = Modbus::REQUEST, .fc = Modbus::READ_HOLDING_REGISTERS, .slaveId = TEST_SLAVE_ID,
                           .regAddress = READ_HOLDING_ADDR, .regCount = 1, .data = {}, .exceptionCode = Modbus::NULL_EXCEPTION };
    Modbus::Frame respB;
    AsyncAnswer answerB;
    const auto startB = answerB.start(secondClient, reqB, respB);
    // A times out & releases the bus: B gets through
    uint32_t t0 = Modbus::TIME_MS();
    while (answerA == Modbus::Client::PENDING && Modbus::TIME_MS() - t0 < Modbus::Client::DEFAULT_REQUEST_TIMEOUT_MS + 300) vTaskDelay(pdMS_TO_TICKS(5));
    t0 = Modbus::TIME_MS();
    while (answerB == Modbus::Client::PENDING && Modbus::TIME_MS() - t0 < Modbus::Client::DEFAULT_REQUEST_TIMEOUT_MS + 300) vTaskDelay(pdMS_TO_TICKS(5)); // B, if it was admitted

    TEST_ASSERT_START();
    TEST_ASSERT_TRUE_MESSAGE(secondReady, "second client init failed");
    TEST_ASSERT_EQUAL(Modbus::Client::SUCCESS, startB);
    TEST_ASSERT_EQUAL(Modbus::Client::ERR_TIMEOUT, answerA);
    TEST_ASSERT_EQUAL(Modbus::Client::SUCCESS, answerB);
    TEST_ASSERT_EQUAL(Modbus::Client::SUCCESS, startA);
    TEST_ASSERT_EQUAL(MBT_INIT_HOLDING_REGISTER_VALUE(READ_HOLDING_ADDR), respB.getRegister(0));

    Modbus::Logger::logln("TEST_SECOND_REQUEST_WAITS_FOR_TIMEOUT - OK");
    Modbus::Logger::logln();
}

// A full event queue already guarantees that the task will wake up.
static volatile uint32_t queueFailureCallbacks = 0;
static volatile Modbus::Client::Result queueFailureResult = Modbus::Client::PENDING;

void test_full_event_queue_still_drains() {
    Modbus::Logger::logln();
    Modbus::Logger::logln("TEST_FULL_EVENT_QUEUE_STILL_DRAINS");

    static bool secondReady = false;
    if (!secondReady) secondReady = secondClient.begin() == Modbus::Client::SUCCESS;
    QueueHandle_t events = ezm_uart.getRegisteredEventQueue();
    TaskHandle_t ifTask = ezm.getRxTxTaskHandle();

    // Hold the interface task while it waits for events. The bus is idle and nothing is being
    // sent: it can only wake up on its queue timeout, a path that takes no lock. Checked anyway
    // once suspended: the interface must be free (TX slot & exchange), otherwise the test gives up.
    const UBaseType_t testPriority = uxTaskPriorityGet(nullptr);
    vTaskPrioritySet(nullptr, tskIDLE_PRIORITY);
    for (int i = 0; i < 100 && eTaskGetState(ifTask) != eBlocked; i++) vTaskDelay(1);
    vTaskPrioritySet(nullptr, testPriority);
    TEST_ASSERT_EQUAL(eBlocked, eTaskGetState(ifTask));
    vTaskSuspend(ifTask);
    uart_event_t filler = {};
    while (xQueueSend(events, &filler, 0) == pdTRUE) {}

    queueFailureCallbacks = 0;
    queueFailureResult = Modbus::Client::PENDING;
    Modbus::Frame req = { .type = Modbus::REQUEST, .fc = Modbus::READ_HOLDING_REGISTERS, .slaveId = TEST_SLAVE_ID,
                          .regAddress = READ_HOLDING_ADDR, .regCount = 1, .data = {}, .exceptionCode = Modbus::NULL_EXCEPTION };
    const auto sendA = client.sendRequest(req, [](Modbus::Client::Result result, const Modbus::Frame*, void*) {
        queueFailureCallbacks = queueFailureCallbacks + 1;
        queueFailureResult = result;
    }, nullptr);

    vTaskResume(ifTask);
    Modbus::Frame out;
    auto second = secondClient.sendRequest(req, out);
    TEST_ASSERT_EQUAL(Modbus::Client::SUCCESS, sendA);
    TEST_ASSERT_EQUAL(Modbus::Client::SUCCESS, second);
    TEST_ASSERT_EQUAL(1, queueFailureCallbacks);
    TEST_ASSERT_EQUAL(Modbus::Client::SUCCESS, queueFailureResult);
}

// -----------------------------------------------------------------------------
// CALLBACK PATH TESTS (SUCCESS & TIMEOUT)
// -----------------------------------------------------------------------------

struct CbData {
    SemaphoreHandle_t sem;
    Modbus::Client::Result res;
    uint16_t value;
};

static void cbStoreResult(Modbus::Client::Result res, const Modbus::Frame* resp, void* ctx) {
    if (ctx) {
        auto* d = static_cast<CbData*>(ctx);
        d->res = res;
        if (res == Modbus::Client::SUCCESS) {
            // For registers, take first value (addr 0)
            if (resp && resp->regCount > 0) d->value = resp->data[0];
        }
        xSemaphoreGive(d->sem);
    }
}

static SemaphoreHandle_t gNoCtxSem = nullptr;
static Modbus::Client::Result gNoCtxRes = Modbus::Client::PENDING;
static void cbNoCtx(Modbus::Client::Result res, const Modbus::Frame* resp, void* ctx) {
    gNoCtxRes = res;
    if (gNoCtxSem) xSemaphoreGive(gNoCtxSem);
}

void test_callback_success() {
    Modbus::Logger::logln();
    Modbus::Logger::logln("TEST_CALLBACK_SUCCESS: ASYNCHRONOUS CALLBACK SUCCESS");
    // ---------- With userCtx ----------
    CbData data{ xSemaphoreCreateBinary(), Modbus::Client::PENDING, 0 };

    Modbus::Frame req = {
        .type = Modbus::REQUEST,
        .fc = Modbus::READ_HOLDING_REGISTERS,
        .slaveId = TEST_SLAVE_ID,
        .regAddress = 0,
        .regCount = 1,
        .data = {},
        .exceptionCode = Modbus::NULL_EXCEPTION
    };

    auto res = client.sendRequest(req, cbStoreResult, &data);
    TEST_ASSERT_EQUAL(Modbus::Client::SUCCESS, res);

    // Wait for callback (<= timeout + margin)
    TEST_ASSERT_EQUAL(pdTRUE, xSemaphoreTake(data.sem, pdMS_TO_TICKS(Modbus::Client::DEFAULT_REQUEST_TIMEOUT_MS + 200)));
    TEST_ASSERT_EQUAL(Modbus::Client::SUCCESS, data.res);

    // ---------- Without userCtx ----------
    gNoCtxSem = xSemaphoreCreateBinary();
    gNoCtxRes = Modbus::Client::PENDING;

    res = client.sendRequest(req, cbNoCtx);
    TEST_ASSERT_EQUAL(Modbus::Client::SUCCESS, res);
    TEST_ASSERT_EQUAL(pdTRUE, xSemaphoreTake(gNoCtxSem, pdMS_TO_TICKS(Modbus::Client::DEFAULT_REQUEST_TIMEOUT_MS + 200)));
    TEST_ASSERT_EQUAL(Modbus::Client::SUCCESS, gNoCtxRes);

    vSemaphoreDelete(data.sem);
    vSemaphoreDelete(gNoCtxSem);
}

void test_callback_timeout() {
    Modbus::Logger::logln();
    Modbus::Logger::logln("TEST_CALLBACK_TIMEOUT: ASYNCHRONOUS CALLBACK TIMEOUT");
    // Suspend server RX task to force timeout
    TaskHandle_t serverRxTask = mbt.getRxTxTaskHandle();
    vTaskSuspend(serverRxTask);
    vTaskDelay(pdMS_TO_TICKS(50));

    // ---------- With userCtx ----------
    CbData data{ xSemaphoreCreateBinary(), Modbus::Client::PENDING, 0 };
    Modbus::Frame req = {
        .type = Modbus::REQUEST,
        .fc = Modbus::READ_HOLDING_REGISTERS,
        .slaveId = TEST_SLAVE_ID,
        .regAddress = 0,
        .regCount = 1,
        .data = {},
        .exceptionCode = Modbus::NULL_EXCEPTION
    };
    auto res = client.sendRequest(req, cbStoreResult, &data);
    TEST_ASSERT_EQUAL(Modbus::Client::SUCCESS, res);
    TEST_ASSERT_EQUAL(pdTRUE, xSemaphoreTake(data.sem, pdMS_TO_TICKS(Modbus::Client::DEFAULT_REQUEST_TIMEOUT_MS + 500)));
    TEST_ASSERT_EQUAL(Modbus::Client::ERR_TIMEOUT, data.res);

    // ---------- Without userCtx ----------
    gNoCtxSem = xSemaphoreCreateBinary();
    gNoCtxRes = Modbus::Client::PENDING;
    res = client.sendRequest(req, cbNoCtx);
    TEST_ASSERT_EQUAL(Modbus::Client::SUCCESS, res);
    TEST_ASSERT_EQUAL(pdTRUE, xSemaphoreTake(gNoCtxSem, pdMS_TO_TICKS(Modbus::Client::DEFAULT_REQUEST_TIMEOUT_MS + 500)));
    TEST_ASSERT_EQUAL(Modbus::Client::ERR_TIMEOUT, gNoCtxRes);

    vSemaphoreDelete(data.sem);
    vSemaphoreDelete(gNoCtxSem);

    // Resume server task
    TEST_ASSERT_EQUAL(ESP_OK, mbt_uart.flush_input());
    vTaskResume(serverRxTask);
    vTaskDelay(pdMS_TO_TICKS(100));
}

// ===================================================================================
// RX ROBUSTNESS TESTS
// ===================================================================================

// Regression: a UART data event whose bytes were no longer in the driver (0-byte read) still grew
// the RX buffer: the stale bytes were counted as received and corrupted the next frame. The server
// task handles that event on an empty driver buffer, then is held before its frame-gap backstop
// (next tick) can discard the stale bytes, so that the request's event is handled right after.
void test_rx_zero_byte_read_keeps_buffer() {
    TaskHandle_t serverRxTask = mbt.getRxTxTaskHandle();
    QueueHandle_t serverEvents = mbt_uart.getRegisteredEventQueue();
    uart_event_t ghost = {};
    ghost.type = UART_DATA;
    ghost.size = 5;
    vTaskDelay(1); // Start of a tick
    bool injected = xQueueSend(serverEvents, &ghost, 0) == pdTRUE;
    while (uxQueueMessagesWaiting(serverEvents) > 0) { }
    delayMicroseconds(100); // Ghost event handled, server task back waiting on its queue
    vTaskSuspend(serverRxTask);

    serverHoldingRegisters[100] = 0x1234;
    Modbus::Frame req = {
        .type = Modbus::REQUEST,
        .fc = Modbus::READ_HOLDING_REGISTERS,
        .slaveId = TEST_SLAVE_ID,
        .regAddress = 100,
        .regCount = 1,
        .data = {},
        .exceptionCode = Modbus::NULL_EXCEPTION
    };
    Modbus::Frame resp;
    AsyncAnswer answer;
    auto sendRes = answer.start(client, req, resp);
    vTaskDelay(pdMS_TO_TICKS(20)); // Request on the wire, queued behind the ghost event
    vTaskResume(serverRxTask);
    uint32_t t0 = Modbus::TIME_MS();
    while (answer == Modbus::Client::PENDING && Modbus::TIME_MS() - t0 < Modbus::Client::DEFAULT_REQUEST_TIMEOUT_MS + 500) {
        vTaskDelay(1);
    }

    TEST_ASSERT_START();
    TEST_ASSERT_TRUE_MESSAGE(injected, "ghost event not injected");
    TEST_ASSERT_EQUAL(Modbus::Client::SUCCESS, sendRes);
    TEST_ASSERT_EQUAL_MESSAGE(Modbus::Client::SUCCESS, answer, "request after a 0-byte read not answered");
    TEST_ASSERT_EQUAL_UINT16(0x1234, resp.data[0]);
}

// Regression: setTimeoutMicroseconds() cast the symbol count to uint8_t before saturating it: a
// long timeout wrapped around to a short one (264 symbols -> 8 instead of the maximum). The applied
// threshold is read back from the frame-gap backstop, which includes it.
void test_uart_long_timeout_saturates() {
    const uint64_t originalGapUs = ezm_uart.getRxFrameGapTimeoutUs();
    TEST_ASSERT_EQUAL(ESP_OK, ezm_uart.setTimeoutThreshold(ModbusHAL::UART::MAX_TOUT_THRESH - 1));
    const auto saturated = ezm_uart.getRxFrameGapTimeoutUs();
    const auto result = ezm_uart.setTimeoutMicroseconds(UINT64_MAX);
    const auto applied = ezm_uart.getRxFrameGapTimeoutUs();
    TEST_ASSERT_EQUAL(ModbusInterface::RTU::SUCCESS, ezm.setSilenceTimeBaud());
    TEST_ASSERT_EQUAL(ESP_OK, result);
    TEST_ASSERT_EQUAL_UINT32(saturated, applied);
    TEST_ASSERT_EQUAL_UINT32(originalGapUs, ezm_uart.getRxFrameGapTimeoutUs());
}

// Regression: begin(&queue) never wrote the driver's event queue to its parameter. Spare HAL on
// UART0 (console on USB), pins left unchanged.
void test_uart_rejects_bad_startup_config() {
    using Uart = ModbusHAL::UART;
    Uart wrongFormat(EZM_SERIAL, 9600, Uart::CONFIG_8E1, EZM_RX, EZM_TX);
    TEST_ASSERT_EQUAL(ESP_ERR_INVALID_ARG, wrongFormat.begin());
    Uart tooSlow(UART_NUM_0, Uart::MIN_BAUD_RATE - 1);
    TEST_ASSERT_EQUAL(ESP_ERR_INVALID_ARG, tooSlow.begin());
    Uart tooFast(UART_NUM_0, Uart::MAX_BAUD_RATE + 1);
    TEST_ASSERT_EQUAL(ESP_ERR_INVALID_ARG, tooFast.begin());
}

void test_uart_begin_returns_event_queue() {
    ModbusHAL::UART::IDFConfig cfg;
    cfg.uartNum = UART_NUM_0;
    ModbusHAL::UART spare(cfg);
    QueueHandle_t queue = nullptr;
    const auto preBaud = spare.setBaudrate(38400);
    const auto preParity = spare.setParity(UART_PARITY_EVEN);
    esp_err_t err = spare.begin(&queue);
    QueueHandle_t registered = spare.getRegisteredEventQueue();
    const auto endErr = spare.end();

    TEST_ASSERT_START();
    TEST_ASSERT_EQUAL(ESP_OK, endErr);
    TEST_ASSERT_EQUAL(ESP_OK, err);
    TEST_ASSERT_EQUAL(ESP_OK, preBaud);
    TEST_ASSERT_EQUAL(ESP_OK, preParity);
    TEST_ASSERT_EQUAL(38400, spare.getBaudrate());
    TEST_ASSERT_EQUAL(ModbusHAL::UART::CONFIG_8E1, spare.getConfig());
    TEST_ASSERT_NOT_NULL(registered);
    TEST_ASSERT_EQUAL_PTR_MESSAGE(registered, queue, "event queue not returned");
}

// Regression: setBaudrate() / setConfig() stored the new value before applying it: when the
// driver refused it, getBaudrate() / getConfig() reported it anyway (used for the RTU timings).
// Spare HAL on UART0, as above.
void test_uart_rejected_setting_keeps_previous() {
    ModbusHAL::UART::IDFConfig cfg;
    cfg.uartNum = UART_NUM_0;
    ModbusHAL::UART spare(cfg);
    esp_err_t beginErr = spare.begin();
    const uint32_t baudBefore = spare.getBaudrate();
    const uint32_t configBefore = spare.getConfig();
    esp_err_t baudErr = spare.setBaudrate(1);
    uint32_t baudAfter = spare.getBaudrate();
    esp_err_t configErr = spare.setConfig(0x00FF00FF); // Invalid data bits
    uint32_t configAfter = spare.getConfig();
    const auto endErr = spare.end();

    TEST_ASSERT_START();
    TEST_ASSERT_EQUAL(ESP_OK, endErr);
    TEST_ASSERT_EQUAL(ESP_OK, beginErr);
    TEST_ASSERT_NOT_EQUAL_MESSAGE(ESP_OK, baudErr, "1 baud accepted by the driver");
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(baudBefore, baudAfter, "rejected baud rate kept");
    TEST_ASSERT_NOT_EQUAL_MESSAGE(ESP_OK, configErr, "invalid config accepted by the driver");
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(configBefore, configAfter, "rejected config kept");
}

// At 1 Mbaud each bit takes 1 us. Read the applied threshold from the frame-gap
// backstop and check that narrowing the format restores the requested count.
void test_uart_symbol_timeout_tracks_format() {
    using Uart = ModbusHAL::UART;
    Uart spare(UART_NUM_0, 1000000);
    const auto started = spare.begin();
    const auto threshold = spare.setTimeoutThreshold(100);
    const auto original = spare.getRxFrameGapTimeoutUs();
    const auto parity = spare.setParity(UART_PARITY_EVEN);
    const auto gap8E1 = spare.getRxFrameGapTimeoutUs();
    uart_parity_t actualParity{};
    const auto readBack = uart_get_parity(UART_NUM_0, &actualParity);
    const auto stop = spare.setStopBits(UART_STOP_BITS_2);
    const auto gap8E2 = spare.getRxFrameGapTimeoutUs();
    const auto reset = spare.setConfig(Uart::CONFIG_8N1);
    const auto restored = spare.getRxFrameGapTimeoutUs();
    const auto endErr = spare.end();

    TEST_ASSERT_START();
    TEST_ASSERT_EQUAL(ESP_OK, endErr);
    TEST_ASSERT_EQUAL(ESP_OK, started);
    TEST_ASSERT_EQUAL(ESP_OK, threshold);
    constexpr unsigned overhead = SOC_UART_FIFO_LEN + Uart::RX_FRAME_GAP_MARGIN_SYMBOLS;
    TEST_ASSERT_EQUAL_UINT32((overhead + 100) * 10, original);
    TEST_ASSERT_EQUAL(ESP_OK, parity);
    TEST_ASSERT_EQUAL(ESP_OK, readBack);
    TEST_ASSERT_EQUAL(UART_PARITY_EVEN, actualParity);
    TEST_ASSERT_EQUAL_UINT32((overhead + 93) * 11, gap8E1);
    TEST_ASSERT_EQUAL(ESP_OK, stop);
    TEST_ASSERT_EQUAL_UINT32((overhead + 85) * 12, gap8E2);
    TEST_ASSERT_EQUAL(ESP_OK, reset);
    TEST_ASSERT_EQUAL_UINT32(original, restored);
}

// ===================================================================================
// RUNTIME UART RECONFIGURATION TESTS
// ===================================================================================

void test_rtu_reply_respects_saturated_rx_timeout() {
    // At 115200 baud and above the UART cannot count 20 ms of idle time.
    // Wait long enough that the previous server TX cannot mask a missing RX guard.
    TEST_ASSERT_EQUAL(ModbusInterface::RTU::SUCCESS, mbt.setSilenceTimeMs(20));
    delay(30);
    uint16_t value = 0;
    const auto start = esp_timer_get_time();
    const auto result = client.read(TEST_SLAVE_ID, Modbus::HOLDING_REGISTER, READ_HOLDING_ADDR, 1, &value);
    const auto elapsed = esp_timer_get_time() - start;
    TEST_ASSERT_EQUAL(ModbusInterface::RTU::SUCCESS, mbt.setSilenceTimeBaud());
    TEST_ASSERT_EQUAL(Modbus::Client::SUCCESS, result);
    TEST_ASSERT_TRUE(elapsed >= 20000);
}

void test_runtime_uart_first_frame() {
    using Uart = ModbusHAL::UART;
    const auto baud = ezm_uart.getBaudrate();
    auto checkLink = [] {
        uint16_t value = 0;
        TEST_ASSERT_EQUAL(Modbus::Client::SUCCESS,
            client.read(TEST_SLAVE_ID, Modbus::HOLDING_REGISTER, READ_HOLDING_ADDR, 1, &value));
        TEST_ASSERT_EQUAL(MBT_INIT_HOLDING_REGISTER_VALUE(READ_HOLDING_ADDR), value);
    };
    const uint32_t rates[] = {38400, 115200, 9600, 115200, 38400, baud};
    for (uint32_t rate : rates) {
        TEST_ASSERT_EQUAL(ESP_OK, ezm_uart.setBaudrate(rate));
        TEST_ASSERT_EQUAL(ESP_OK, mbt_uart.setBaudrate(rate));
        checkLink();
        const auto applied = ezm_uart.getRxFrameGapTimeoutUs();
        TEST_ASSERT_EQUAL(ModbusInterface::RTU::SUCCESS, ezm.setSilenceTimeBaud());
        TEST_ASSERT_EQUAL_UINT32(applied, ezm_uart.getRxFrameGapTimeoutUs());
    }
    const auto cfg = ezm_uart.getConfig();
    TEST_ASSERT_EQUAL(ESP_OK, ezm_uart.setBaudrate(115200));
    TEST_ASSERT_EQUAL(ESP_OK, mbt_uart.setBaudrate(115200));
    TEST_ASSERT_EQUAL(ESP_OK, ezm_uart.setParity(UART_PARITY_EVEN));
    TEST_ASSERT_EQUAL(ESP_OK, mbt_uart.setParity(UART_PARITY_EVEN));
    TEST_ASSERT_EQUAL(Uart::CONFIG_8E1, ezm_uart.getConfig());
    checkLink();
    TEST_ASSERT_EQUAL(ModbusInterface::RTU::SUCCESS, ezm.setSilenceTimeMs(9));
    TEST_ASSERT_EQUAL(ESP_OK, ezm_uart.setStopBits(UART_STOP_BITS_2));
    TEST_ASSERT_EQUAL(ESP_OK, mbt_uart.setStopBits(UART_STOP_BITS_2));
    TEST_ASSERT_EQUAL(Uart::CONFIG_8E2, ezm_uart.getConfig());
    checkLink();
    TEST_ASSERT_EQUAL(ModbusInterface::RTU::SUCCESS, ezm.setSilenceTimeMs(9));
    // Exercise seven-bit configuration, then restore eight bits for binary RTU.
    TEST_ASSERT_EQUAL(ESP_OK, ezm_uart.setDataBits(UART_DATA_7_BITS));
    TEST_ASSERT_EQUAL(Uart::CONFIG_7E2, ezm_uart.getConfig());
    TEST_ASSERT_EQUAL(ESP_OK, ezm_uart.setDataBits(UART_DATA_8_BITS));
    checkLink();
    TEST_ASSERT_EQUAL(ESP_OK, ezm_uart.setBaudrate(38400));
    const auto manual = ezm_uart.getRxFrameGapTimeoutUs();
    TEST_ASSERT_EQUAL(ModbusInterface::RTU::SUCCESS, ezm.setSilenceTimeMs(9));
    TEST_ASSERT_EQUAL_UINT32(manual, ezm_uart.getRxFrameGapTimeoutUs());
    TEST_ASSERT_EQUAL(ESP_OK, ezm_uart.setConfig(cfg));
    TEST_ASSERT_EQUAL(ESP_OK, mbt_uart.setConfig(cfg));
    TEST_ASSERT_EQUAL(ESP_OK, ezm_uart.setBaudrate(baud));
    TEST_ASSERT_EQUAL(ESP_OK, mbt_uart.setBaudrate(baud));
    checkLink();
    TEST_ASSERT_EQUAL(ModbusInterface::RTU::SUCCESS, ezm.setSilenceTimeBaud());
}

// A short broadcast fits in the FIFO. With an IDF TX ring on dual-core S3,
// uart_wait_tx_done could see idle before the first byte left the ring.
// No device response is involved, so completion must cover the wire time.
void test_short_broadcast_waits_for_tx() {
    const auto baud = ezm_uart.getBaudrate();
    TEST_ASSERT_EQUAL(ESP_OK, ezm_uart.setBaudrate(9600));
    TEST_ASSERT_EQUAL(ESP_OK, mbt_uart.setBaudrate(9600));
    const uint16_t value = serverHoldingRegisters[BROADCAST_START_ADDR];
    int64_t shortest = INT64_MAX;
    for (int i = 0; i < 4; ++i) {
        const auto start = esp_timer_get_time();
        const auto result = client.write(BROADCAST_SLAVE_ID, Modbus::HOLDING_REGISTER,
                                         BROADCAST_START_ADDR, 1, &value);
        const auto elapsed = esp_timer_get_time() - start;
        TEST_ASSERT_EQUAL(Modbus::Client::SUCCESS, result);
        if (elapsed < shortest) shortest = elapsed;
    }
    vTaskDelay(pdMS_TO_TICKS(20));
    TEST_ASSERT_EQUAL(ESP_OK, mbt_uart.setBaudrate(baud));
    TEST_ASSERT_EQUAL(ESP_OK, ezm_uart.setBaudrate(baud));
    // FC06 is 8 bytes of 8N1 at 9600 baud (8333 us). Allow clock tolerance.
    TEST_ASSERT_TRUE_MESSAGE(shortest >= 8100, "broadcast completed before transmission");
}

void test_long_tx_at_low_baud() {
    const auto baud = ezm_uart.getBaudrate();
    if (mbt_uart.isSoftDE()) {
        TEST_ASSERT_EQUAL(ESP_OK, mbt_uart.setRS485Mode(false));
        TEST_ASSERT_EQUAL(ESP_OK, mbt_uart.setConfig(mbt_uart.getConfig()));
        TEST_ASSERT_FALSE(mbt_uart.isSoftDE());
        TEST_ASSERT_EQUAL(ESP_OK, mbt_uart.setRS485Mode(true));
        TEST_ASSERT_TRUE(mbt_uart.isSoftDE());
    }
    // The C6 LP-UART cannot run this slowly. Time the HP transmitter alone.
    uint8_t bytes[255]{};
    for (uint32_t rate : {2400u, 1200u}) {
        TEST_ASSERT_EQUAL(ESP_OK, ezm_uart.setBaudrate(rate));
        const int64_t start = esp_timer_get_time();
        const auto sent = ezm_uart.write(bytes, sizeof(bytes));
        const auto elapsed = esp_timer_get_time() - start;
        TEST_ASSERT_EQUAL(sizeof(bytes), sent);
        TEST_ASSERT_TRUE(elapsed >= int64_t(sizeof(bytes)) * 9500000 / rate);
        vTaskDelay(pdMS_TO_TICKS(100));
    }
    TEST_ASSERT_EQUAL(ESP_OK, ezm_uart.setBaudrate(baud));
}

void test_runtime_uart_reconfig() {
    Modbus::Logger::logln();
    Modbus::Logger::logln("TEST_RUNTIME_UART_RECONFIG: CHANGE BAUDRATE + SERIAL CONFIG AT RUNTIME");

    // Save original config
    const uint32_t origBaud = ezm_uart.getBaudrate();
    const uint32_t origConfig = ezm_uart.getConfig();

    // 1) Sanity check: read at current config -> should work
    {
        Modbus::Frame req = {
            .type = Modbus::REQUEST,
            .fc = Modbus::READ_HOLDING_REGISTERS,
            .slaveId = TEST_SLAVE_ID,
            .regAddress = READ_HOLDING_ADDR,
            .regCount = 1,
            .data = {},
            .exceptionCode = Modbus::NULL_EXCEPTION
        };
        Modbus::Frame resp;
        auto res = client.sendRequest(req, resp);  // nullptr = synchronous
        TEST_ASSERT_EQUAL_MESSAGE(Modbus::Client::SUCCESS, res, "Baseline read before reconfig should succeed");
        TEST_ASSERT_EQUAL_MESSAGE(MBT_INIT_HOLDING_REGISTER_VALUE(READ_HOLDING_ADDR), resp.getRegister(0),
            "Baseline read value mismatch");
    }

    // 2) Reconfigure BOTH sides to 19200 8E1
    const uint32_t newBaud = 19200;
    const uint32_t newConfig = ModbusHAL::UART::CONFIG_8E1;

    TEST_ASSERT_EQUAL(ESP_OK, ezm_uart.setBaudrate(newBaud));
    TEST_ASSERT_EQUAL(ESP_OK, ezm_uart.setConfig(newConfig));
    TEST_ASSERT_EQUAL(ESP_OK, mbt_uart.setBaudrate(newBaud));
    TEST_ASSERT_EQUAL(ESP_OK, mbt_uart.setConfig(newConfig));
    vTaskDelay(pdMS_TO_TICKS(50)); // Let hardware settle

    // Flush stale data from both sides
    TEST_ASSERT_EQUAL(ESP_OK, ezm_uart.flush_input());
    TEST_ASSERT_EQUAL(ESP_OK, mbt_uart.flush_input());
    vTaskDelay(pdMS_TO_TICKS(20));

    // 3) Read again -> should succeed at new config
    {
        Modbus::Frame req = {
            .type = Modbus::REQUEST,
            .fc = Modbus::READ_HOLDING_REGISTERS,
            .slaveId = TEST_SLAVE_ID,
            .regAddress = READ_HOLDING_ADDR,
            .regCount = 1,
            .data = {},
            .exceptionCode = Modbus::NULL_EXCEPTION
        };
        Modbus::Frame resp;
        auto res = client.sendRequest(req, resp);
        TEST_ASSERT_EQUAL_MESSAGE(Modbus::Client::SUCCESS, res, "Read after reconfig to 19200 8E1 should succeed");
        TEST_ASSERT_EQUAL_MESSAGE(MBT_INIT_HOLDING_REGISTER_VALUE(READ_HOLDING_ADDR), resp.getRegister(0),
            "Read value after reconfig mismatch");
    }

    // 4) Restore original config
    TEST_ASSERT_EQUAL(ESP_OK, ezm_uart.setBaudrate(origBaud));
    TEST_ASSERT_EQUAL(ESP_OK, ezm_uart.setConfig(origConfig));
    TEST_ASSERT_EQUAL(ESP_OK, mbt_uart.setBaudrate(origBaud));
    TEST_ASSERT_EQUAL(ESP_OK, mbt_uart.setConfig(origConfig));
    vTaskDelay(pdMS_TO_TICKS(50));
    TEST_ASSERT_EQUAL(ESP_OK, ezm_uart.flush_input());
    TEST_ASSERT_EQUAL(ESP_OK, mbt_uart.flush_input());
    vTaskDelay(pdMS_TO_TICKS(20));

    // 5) Verify restored config works
    {
        Modbus::Frame req = {
            .type = Modbus::REQUEST,
            .fc = Modbus::READ_HOLDING_REGISTERS,
            .slaveId = TEST_SLAVE_ID,
            .regAddress = READ_HOLDING_ADDR,
            .regCount = 1,
            .data = {},
            .exceptionCode = Modbus::NULL_EXCEPTION
        };
        Modbus::Frame resp;
        auto res = client.sendRequest(req, resp);
        TEST_ASSERT_EQUAL_MESSAGE(Modbus::Client::SUCCESS, res, "Read after restoring original config should succeed");
        TEST_ASSERT_EQUAL_MESSAGE(MBT_INIT_HOLDING_REGISTER_VALUE(READ_HOLDING_ADDR), resp.getRegister(0),
            "Read value after restore mismatch");
    }
}

// Regression: the interface destructor slept 150 ms instead of waiting for its task,
// which can be busy for much longer (here transmitting a ~255-byte frame, ~270 ms at
// 9600 baud), then deleted its queue set while the UART event queue was not empty (the
// wake-up event it had just posted was never consumed): FreeRTOS refuses to remove a
// non-empty queue from a set, so the UART queue kept a reference to the freed set and
// no interface could be attached to that UART anymore.
// The request targets an absent slave, so that no RX traffic follows.
// Destroys & recreates the shared `ezm` interface (end of the suite).
void test_destroy_while_transmitting() {
    Modbus::Logger::logln();
    Modbus::Logger::logln("TEST_DESTROY_WHILE_TRANSMITTING");

    // Slow line so that the transmission lasts ~270 ms (the suite runs at a high baud rate)
    const uint32_t origBaud = ezm_uart.getBaudrate();
    TEST_ASSERT_EQUAL(ESP_OK, ezm_uart.setBaudrate(9600));

    vTaskDelay(pdMS_TO_TICKS(50)); // Let the idle task clean up tasks deleted by previous tests
    const UBaseType_t baseline = uxTaskGetNumberOfTasks();
    client.~Client(); // The application goes first (rebuilt at the end)

    Modbus::Frame req = {
        .type = Modbus::REQUEST,
        .fc = Modbus::WRITE_MULTIPLE_REGISTERS,
        .slaveId = 99, // No server answers this ID
        .regAddress = 0,
        .regCount = Modbus::MAX_REGISTERS_WRITE,
        .data = {},
        .exceptionCode = Modbus::NULL_EXCEPTION
    };
    Modbus::Exchange slot;
    const auto sendRes = ezm.submit(slot, req, [](Modbus::Exchange::Result, const Modbus::Frame*, void*) {});
    vTaskDelay(pdMS_TO_TICKS(20)); // The interface task is now transmitting

    ezm.close(&slot);
    ezm.~RTU();
    const UBaseType_t afterDestroy = uxTaskGetNumberOfTasks();
    vTaskDelay(pdMS_TO_TICKS(500)); // Before the fix, let the still-running task end before reusing the object

    TEST_ASSERT_EQUAL(ESP_OK, ezm_uart.setBaudrate(origBaud));
    new (&ezm) ModbusInterface::RTU(ezm_uart, Modbus::MASTER);
    const auto beginRes = ezm.begin();
    new (&client) Modbus::Client(ezm);
    TEST_ASSERT_EQUAL(Modbus::Client::SUCCESS, client.begin());

    TEST_ASSERT_START();
    TEST_ASSERT_EQUAL_MESSAGE(Modbus::Exchange::SUCCESS, sendRes, "cannot start the transmission");
    TEST_ASSERT_EQUAL_MESSAGE(baseline - 1, afterDestroy, "interface task still running after destruction");
    TEST_ASSERT_EQUAL_MESSAGE(ModbusInterface::IInterface::SUCCESS, beginRes, "cannot attach a new interface to the UART");
    TEST_ASSERT_EQUAL_MESSAGE(baseline, uxTaskGetNumberOfTasks(), "unexpected task count after re-init");

    Modbus::Logger::logln("TEST_DESTROY_WHILE_TRANSMITTING - OK");
    Modbus::Logger::logln();
}

// Interface destruction/re-creation while the UART keeps receiving: the UART driver posts
// events continuously. The interface waits on the UART event queue alone (no QueueSet), so
// there is nothing to detach: every re-creation must succeed.
static constexpr int RECREATE_STRESS_CYCLES = 20;
static volatile bool rxStressRunning = false;
static std::atomic<bool> rxStressSent{false};
static StaticTask_t rxStressTaskTcb;
static StackType_t rxStressTaskStack[2048];

// Sends garbage bytes to the EZModbus master's RX every 2 ms (from the server side UART)
static void rxStressSenderTask(void*) {
    const uint8_t garbage[8] = { 0x55, 0xAA, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06 };
    while (rxStressRunning) {
        if (mbt_uart.write(garbage, sizeof(garbage)) == sizeof(garbage)) rxStressSent = true;
        vTaskDelay(pdMS_TO_TICKS(2));
    }
    rxStressRunning = true; // Ack: the task no longer uses the UART
    vTaskSuspend(nullptr);
}

// Last test of the suite: it destroys & recreates the shared `ezm` interface.
void test_recreate_under_rx_traffic() {
    Modbus::Logger::logln();
    Modbus::Logger::logln("TEST_RECREATE_UNDER_RX_TRAFFIC");

    vTaskDelay(pdMS_TO_TICKS(50)); // Let the idle task clean up tasks deleted by previous tests
    const UBaseType_t baseline = uxTaskGetNumberOfTasks();

    rxStressRunning = true;
    TaskHandle_t sender = xTaskCreateStatic(rxStressSenderTask, "rxStress", sizeof(rxStressTaskStack) / sizeof(StackType_t),
                                            nullptr, tskIDLE_PRIORITY + 1, rxStressTaskStack, &rxStressTaskTcb);
    TEST_ASSERT_NOT_NULL(sender);
    client.~Client(); // The application goes first (rebuilt at the end)

    int failedCycle = -1;
    for (int i = 0; i < RECREATE_STRESS_CYCLES && failedCycle < 0; i++) {
        ezm.~RTU();
        vTaskDelay(pdMS_TO_TICKS(5)); // UART events keep coming meanwhile
        new (&ezm) ModbusInterface::RTU(ezm_uart, Modbus::MASTER);
        if (ezm.begin() != ModbusInterface::IInterface::SUCCESS) failedCycle = i;
        vTaskDelay(pdMS_TO_TICKS(10 + (i % 7) * 3));
    }

    // Stop the sender (it acks by setting the flag back)
    rxStressRunning = false;
    uint32_t t0 = millis();
    while (!rxStressRunning && millis() - t0 < 500) vTaskDelay(pdMS_TO_TICKS(5));
    vTaskDelete(sender);
    new (&client) Modbus::Client(ezm);
    TEST_ASSERT_EQUAL(Modbus::Client::SUCCESS, client.begin());

    TEST_ASSERT_START();
    TEST_ASSERT_TRUE(rxStressSent.load());
    TEST_ASSERT_EQUAL_MESSAGE(-1, failedCycle, "interface begin() failed after a re-creation under RX traffic");
    TEST_ASSERT_EQUAL_MESSAGE(baseline, uxTaskGetNumberOfTasks(), "unexpected task count after the stress test");

    Modbus::Logger::logln("TEST_RECREATE_UNDER_RX_TRAFFIC - OK");
    Modbus::Logger::logln();
}

// User code may define its own global names matching EZModbus internal helpers (here a
// mutex, a buffer, a time function...): EZModbus keeps them out of the global namespace, so
// that including it never collides with user code (this test fails to compile otherwise).
class Mutex { public: int id = 1; };
struct Lock { int id = 2; };
struct ByteBuffer { int id = 3; };
class BinarySemaphore { public: int id = 4; };
inline uint32_t TIME_MS() { return 42; }
inline uint64_t TIME_US() { return 43; }
inline void WAIT_MS(uint32_t) {}
inline void WAIT_US(uint32_t) {}

void test_user_names_dont_collide() {
    Mutex mutex; Lock lock; ByteBuffer buffer; BinarySemaphore semaphore;
    WAIT_MS(0); WAIT_US(0);
    TEST_ASSERT_EQUAL(1, mutex.id);
    TEST_ASSERT_EQUAL(2, lock.id);
    TEST_ASSERT_EQUAL(3, buffer.id);
    TEST_ASSERT_EQUAL(4, semaphore.id);
    TEST_ASSERT_EQUAL(42, TIME_MS());
    TEST_ASSERT_EQUAL(43, (uint32_t)TIME_US());
}

void setup() {
    // Debug port
    Serial.setTxBufferSize(2048);
    Serial.setRxBufferSize(2048);
    Serial.begin(115200);

    // Initialize UART HAL for client
    Modbus::Logger::logln("[setup] Initializing client UART HAL...");
    esp_err_t uart_init_res = ezm_uart.begin();
    if (uart_init_res != ESP_OK) {
        Modbus::Logger::logln("[setup] Client UART HAL initialization failed");
        return;
    }
    Modbus::Logger::logln("[setup] Client UART HAL initialized");

    // Initialize UART HAL for server
    Modbus::Logger::logln("[setup] Initializing server UART HAL...");
    uart_init_res = mbt_uart.begin();
    if (uart_init_res != ESP_OK) {
        Modbus::Logger::logln("[setup] Server UART HAL initialization failed");
        return;
    }
    Modbus::Logger::logln("[setup] Server UART HAL initialized");

    // EZModbus init
    auto ifcInitRes = ezm.begin();
    if (ifcInitRes != ModbusInterface::IInterface::SUCCESS) {
        Modbus::Logger::logln("[setup] EZModbus RTU interface initialization failed");
        return;
    }
    Modbus::Logger::logln("[setup] EZModbus RTU interface initialized");
    auto clientInitRes = client.begin();
    if (clientInitRes != Modbus::Client::SUCCESS) {
        Modbus::Logger::logln("[setup] EZModbus Client initialization failed");
        return;
    }
    Modbus::Logger::logln("[setup] EZModbus Client initialized");

    // Run Modbus test server task on core 0 (main test thread on core 1)
    xTaskCreatePinnedToCore(ModbusTestServerTask, "ModbusTestServerTask", 16384, NULL, 5, &modbusTestServerTaskHandle, 0);
    while (!modbusTestServerTaskInitialized) {
        vTaskDelay(pdMS_TO_TICKS(1));
    } // Wait for the task to be looping
    Modbus::Logger::logln("[setup] ModbusTestServer task initialized, starting tests...");

    // Run tests
    UNITY_BEGIN();
    RUN_TEST(test_user_names_dont_collide);

    // Register all generated tests
    #define X(Name, ReadSingle, ReadMulti, Addr, Expect, FC) \
        RUN_TEST(test_read_##Name##_sync); \
        RUN_TEST(test_read_##Name##_async); \
        RUN_TEST(test_read_multiple_##Name); \
        RUN_TEST(test_read_multiple_##Name##_async); \
        RUN_TEST(test_read_max_##Name);
    READ_TESTS
    #undef X
    
    // Register all generated tests
    #define X(Name, WriteSingle, WriteMulti, Addr, TestValue, SingleFC, MultiFC) \
        RUN_TEST(test_write_##Name##_sync); \
        RUN_TEST(test_write_##Name##_async); \
        RUN_TEST(test_write_multiple_##Name); \
        RUN_TEST(test_write_multiple_##Name##_async); \
        RUN_TEST(test_write_max_##Name);
    WRITE_TESTS
    #undef X
    
    RUN_TEST(test_request_timeout);
    RUN_TEST(test_modbus_exceptions);
    RUN_TEST(test_invalid_parameters);
    RUN_TEST(test_broadcast_read_rejected);
    RUN_TEST(test_broadcast);
    RUN_TEST(test_callback_success);
    RUN_TEST(test_callback_timeout);
    RUN_TEST(test_concurrent_calls);
    RUN_TEST(test_second_request_waits_for_timeout);
    RUN_TEST(test_full_event_queue_still_drains);

    // Helper template tests
    RUN_TEST(test_helper_read_uint16_holding_registers);
    RUN_TEST(test_helper_read_uint16_coils);
    RUN_TEST(test_helper_write_uint16_holding_registers);
    RUN_TEST(test_helper_write_uint16_coils);
    RUN_TEST(test_helper_read_bool_coils);
    RUN_TEST(test_helper_write_bool_coils);
    RUN_TEST(test_helper_rejects_bool_registers);
    RUN_TEST(test_helper_exception_illegal_address);
    RUN_TEST(test_helper_exception_vs_transport_error);
    RUN_TEST(test_helper_invalid_regtype);
    RUN_TEST(test_helper_null_buffer);
    RUN_TEST(test_helper_qty_zero);
    RUN_TEST(test_helper_write_readonly_regtype);
    RUN_TEST(test_helper_write_oversized_qty);

    // RX robustness tests
    RUN_TEST(test_rx_zero_byte_read_keeps_buffer);
    RUN_TEST(test_uart_long_timeout_saturates);
    RUN_TEST(test_uart_rejects_bad_startup_config);
    RUN_TEST(test_uart_begin_returns_event_queue);
    RUN_TEST(test_uart_rejected_setting_keeps_previous);
    RUN_TEST(test_uart_symbol_timeout_tracks_format);

    // Runtime reconfiguration tests
    RUN_TEST(test_runtime_uart_reconfig);
    RUN_TEST(test_rtu_reply_respects_saturated_rx_timeout);
    RUN_TEST(test_runtime_uart_first_frame);
    RUN_TEST(test_short_broadcast_waits_for_tx);
    RUN_TEST(test_long_tx_at_low_baud);

    // Lifecycle (last: destroys & recreates the shared interface)
    RUN_TEST(test_destroy_while_transmitting);
    RUN_TEST(test_recreate_under_rx_traffic);

    UNITY_END();
}

void loop() {
    // Reopen Serial port after Unity closes it
    vTaskDelay(pdMS_TO_TICKS(1000));
    Serial.begin();
    
    // Nothing to do here
    Serial.println("Idling...");
    vTaskDelay(pdMS_TO_TICKS(1000));
}
