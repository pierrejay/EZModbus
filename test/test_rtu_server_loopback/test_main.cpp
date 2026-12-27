#include <Arduino.h>
#include <atomic>
#include <unity.h>
#include <EZModbus.h>
#include "ModbusTestAgent.h"
#include "ModbusTestClient.h"
#include <utils/ModbusLogger.hpp>

// Pin / port / baud definitions - overridable per-environment via build flags.
// The test AGENT needs a HardwareSerial, so it always sits on the EZM_* side (which
// carries one on every board); the EZModbus server under test sits on the MBT_* side
// (an IDF port, e.g. the LP-UART on the C6). Both sides are the same two ports used by
// the other loopback suites, so one set of jumpers works. Defaults target the XIAO S3.
#ifndef EZM_SERIAL
    #define EZM_SERIAL Serial1        // Test agent HardwareSerial instance (HP UART)
#endif
#ifndef EZM_RX
    #define EZM_RX D5                 // Test agent RX
#endif
#ifndef EZM_TX
    #define EZM_TX D6                 // Test agent TX
#endif
#ifndef MBT_UART_NUM
    #define MBT_UART_NUM UART_NUM_2   // EZModbus server IDF port (can be LP_UART_NUM_0)
#endif
#ifndef MBT_RX
    #define MBT_RX D7                 // EZModbus server RX
#endif
#ifndef MBT_TX
    #define MBT_TX D8                 // EZModbus server TX
#endif
#ifndef UART_BAUD_RATE
    #define UART_BAUD_RATE 9600
#endif

// Create our test agent and client
ModbusTestAgent agent(EZM_SERIAL, 20000);
ModbusTestClient testClient(agent);

#define HOLDING_REGISTERS 3
#define INPUT_REGISTERS 4
#define COILS 0
#define DISCRETE_INPUTS 1

// EZModbus RTU server with two slave IDs
ModbusHAL::UART::IDFConfig ezm_cfg = {
    .uartNum = MBT_UART_NUM,
    .baud = UART_BAUD_RATE,
    .config = ModbusHAL::UART::CONFIG_8N1,
    .rxPin = MBT_RX,
    .txPin = MBT_TX
};
ModbusHAL::UART ezm_uart(ezm_cfg);
ModbusInterface::RTU rtu(ezm_uart, Modbus::SLAVE);

using namespace Modbus;
constexpr size_t Count = 20;
std::atomic<bool> coils[Count], inputs[Count];
std::atomic<uint16_t> holding[Count], sensors[Count], probe{0x1234}, last{0xffff}, zero{0};
WordStore<96> store;
Modbus::Server server(rtu, store, 1);

// The backing data is only accessed by the RTU task, including readback.
uint16_t block[] = {1000, 1001, 1002, 1003};
uint16_t limits[] = {3000, 3001, 3002, 3003};
uint16_t sparse[] = {4000, 4001};

ExceptionCode readBlock(const Word& word, uint16_t* out, const RequestInfo&) {
    std::copy_n(word.ctx<uint16_t>(), word.nbRegs, out);
    return NULL_EXCEPTION;
}
ExceptionCode writeBlock(const Word& word, const uint16_t* in, const RequestInfo&) {
    if (in[0] > in[1]) return ILLEGAL_DATA_VALUE;
    std::copy_n(in, word.nbRegs, word.ctx<uint16_t>());
    return NULL_EXCEPTION;
}
ExceptionCode readSensor(const Word& word, uint16_t* out, const RequestInfo&) {
    for (size_t i = 0; i < word.nbRegs; ++i) out[i] = 10 * word.startAddr + i;
    return NULL_EXCEPTION;
}

constexpr Word gapWords[] = {
    {HOLDING_REGISTER, 110, 3, readSensor},
    {HOLDING_REGISTER, 300, 2, readSensor},
    {HOLDING_REGISTER, 305, 2, readSensor},
    {HOLDING_REGISTER, 400, 2, readBlock, writeBlock, sparse},
    {INPUT_REGISTER, 100, 3, readSensor},
};
static_assert(isValidWordTable(gapWords));
Modbus::Server permissive(rtu, gapWords, 2, false);

void start_servers() {
    for (uint16_t i = 0; i < Count; ++i) {
        const auto address = uint16_t(i + 1);
        coils[i] = inputs[i] = true;
        holding[i] = sensors[i] = address;
        TEST_ASSERT_EQUAL(Modbus::Server::SUCCESS, store.add({COIL, address, coils[i]}));
        TEST_ASSERT_EQUAL(Modbus::Server::SUCCESS, store.add({INPUT_REGISTER, address, sensors[i]}));
        TEST_ASSERT_EQUAL(Modbus::Server::SUCCESS, store.add({DISCRETE_INPUT, address, inputs[i]}));
        TEST_ASSERT_EQUAL(Modbus::Server::SUCCESS, store.add({HOLDING_REGISTER, address, holding[i]}));
    }
    const Word extra[] = {
        {HOLDING_REGISTER, 0, zero},
        {HOLDING_REGISTER, 21, 4, readBlock, writeBlock, limits},
        {HOLDING_REGISTER, 25, 1, readSensor},
        {HOLDING_REGISTER, 100, 4, readBlock, writeBlock, block},
        {HOLDING_REGISTER, 500, probe},
        {HOLDING_REGISTER, 65535, last},
        {INPUT_REGISTER, 21, 2, readSensor},
        {INPUT_REGISTER, 23, 2, readSensor},
        {INPUT_REGISTER, 25, 2, readSensor},
    };
    for (const auto& word : extra) TEST_ASSERT_EQUAL(Modbus::Server::SUCCESS, store.add(word));
    TEST_ASSERT_EQUAL(Modbus::Server::SUCCESS, server.begin());
    TEST_ASSERT_EQUAL(Modbus::Server::SUCCESS, permissive.begin());
    TEST_ASSERT_EQUAL(Modbus::Server::ERR_WORD_FROZEN, store.add(extra[0]));
}

void flushSerialBuffer(HardwareSerial& port) {
    while (port.available()) {
        port.read();
    }
}

void setUp() {
    // Clear both RX buffers before each test
    vTaskDelay(pdMS_TO_TICKS(10));
    TEST_ASSERT_EQUAL(ESP_OK, ezm_uart.flush_input());
    flushSerialBuffer(EZM_SERIAL);
    vTaskDelay(pdMS_TO_TICKS(10));
}

void tearDown() {
    Modbus::Logger::waitQueueFlushed();
    Serial.flush();
}

#define TEST_ASSERT_START() Modbus::Logger::waitQueueFlushed()

void single_reads_and_writes() {
    for (uint16_t address = 1; address <= Count; ++address) {
        TEST_ASSERT_EQUAL(address, testClient.holdingRegisterRead(1, address));
        TEST_ASSERT_EQUAL(address, testClient.inputRegisterRead(1, address));
        TEST_ASSERT_EQUAL(1, testClient.coilRead(1, address));
        TEST_ASSERT_EQUAL(1, testClient.discreteInputRead(1, address));
        TEST_ASSERT_EQUAL(1, testClient.holdingRegisterWrite(1, address, 42));
        TEST_ASSERT_EQUAL(42, holding[address - 1].load());
        TEST_ASSERT_EQUAL(1, testClient.coilWrite(1, address, 0));
        TEST_ASSERT_FALSE(coils[address - 1].load());
        holding[address - 1] = address;
        coils[address - 1] = true;
    }
}

void writeRange(uint8_t id, int type, uint16_t address, std::initializer_list<uint16_t> values, bool accepted) {
    TEST_ASSERT_EQUAL(1, testClient.beginTransmission(id, type, address, values.size()));
    for (auto v : values) TEST_ASSERT_EQUAL(1, testClient.write(v));
    TEST_ASSERT_EQUAL(accepted, testClient.endTransmission());
}

void readRange(uint8_t id, int type, uint16_t address, std::initializer_list<uint16_t> values) {
    TEST_ASSERT_EQUAL(values.size(), testClient.requestFrom(id, type, address, values.size()));
    TEST_ASSERT_EQUAL(values.size(), testClient.available());
    for (auto v : values) TEST_ASSERT_EQUAL(v, testClient.read());
}

void multiple_reads_and_writes() {
    for (auto type : {HOLDING_REGISTERS, INPUT_REGISTERS})
        readRange(1, type, 1, {1,2,3,4,5,6,7,8,9,10});
    for (auto type : {COILS, DISCRETE_INPUTS})
        readRange(1, type, 1, {1,1,1,1,1,1,1,1,1,1});
    writeRange(1, HOLDING_REGISTERS, 1, {42,43,44,45,46,47,48,49,50,51}, true);
    readRange(1, HOLDING_REGISTERS, 1, {42,43,44,45,46,47,48,49,50,51});
    writeRange(1, COILS, 1, {1,0,1,0,1,0,1,0,1,0}, true);
    readRange(1, COILS, 1, {1,0,1,0,1,0,1,0,1,0});
}

void strict_map_rejects_missing_addresses() {
    for (auto type : {HOLDING_REGISTERS, INPUT_REGISTERS, COILS, DISCRETE_INPUTS}) {
        for (auto start : {19, 50}) {
            TEST_ASSERT_EQUAL(0, testClient.requestFrom(1, type, start, 10));
            TEST_ASSERT_EQUAL_STRING("Illegal data address", testClient.lastError());
            TEST_ASSERT_EQUAL(0, testClient.available());
        }
    }
    TEST_ASSERT_EQUAL(-1, testClient.holdingRegisterRead(1, 50));
    TEST_ASSERT_EQUAL(-1, testClient.inputRegisterRead(1, 50));
    TEST_ASSERT_EQUAL(-1, testClient.coilRead(1, 50));
    TEST_ASSERT_EQUAL(-1, testClient.discreteInputRead(1, 50));
    TEST_ASSERT_EQUAL(0, testClient.holdingRegisterWrite(1, 50, 42));
    TEST_ASSERT_EQUAL(0, testClient.coilWrite(1, 50, 1));
    for (auto type : {HOLDING_REGISTERS, COILS}) {
        writeRange(1, type, 50, {1, 1}, false);
        TEST_ASSERT_EQUAL_STRING("Illegal data address", testClient.lastError());
        writeRange(1, type, 20, {0, 0}, false);
        TEST_ASSERT_EQUAL_STRING("Illegal data address", testClient.lastError());
    }
    TEST_ASSERT_EQUAL(20, holding[19].load());
    TEST_ASSERT_TRUE(coils[19].load());
}

void grouped_read_and_write() {
    readRange(1, INPUT_REGISTERS, 21, {210,211,230,231,250,251});
    readRange(1, HOLDING_REGISTERS, 20, {20,3000,3001,3002,3003,250});
    // A read-only final Word prevents all effects, including the first scalar.
    writeRange(1, HOLDING_REGISTERS, 20, {9,1,2,3,4,5}, false);
    TEST_ASSERT_EQUAL_STRING("Illegal data address", testClient.lastError());
    TEST_ASSERT_EQUAL(20, holding[19].load());
    // An application refusal occurs after structural validation and can be partial.
    writeRange(1, HOLDING_REGISTERS, 20, {8,4,3,2,1}, false);
    TEST_ASSERT_EQUAL_STRING("Illegal data value", testClient.lastError());
    readRange(1, HOLDING_REGISTERS, 20, {8,3000,3001,3002,3003});
    writeRange(1, HOLDING_REGISTERS, 20, {7,1,2,3,4}, true);
    readRange(1, HOLDING_REGISTERS, 20, {7,1,2,3,4});
    TEST_ASSERT_EQUAL(0, testClient.beginTransmission(1, DISCRETE_INPUTS, 1, 1));
}

void gap_handling() {
    readRange(2, HOLDING_REGISTERS, 105, {0,0,0,0,0,1100,1101,1102,0,0});
    readRange(2, INPUT_REGISTERS, 100, {1000,1001,1002,0,0,0,0,0,0,0,0});
    readRange(2, DISCRETE_INPUTS, 200, {0,0,0,0,0,0,0,0,0,0,0});
    readRange(2, HOLDING_REGISTERS, 300, {3000,3001,0,0,0,3050,3051});
    writeRange(2, HOLDING_REGISTERS, 399, {9999,5000,5001,9999}, true);
    readRange(2, HOLDING_REGISTERS, 399, {0,5000,5001,0});
    writeRange(2, HOLDING_REGISTERS, 401, {9,9}, false);
    readRange(2, HOLDING_REGISTERS, 400, {5000,5001});
}

void address_boundaries() {
    TEST_ASSERT_EQUAL(0, testClient.holdingRegisterRead(1, 0));
    TEST_ASSERT_EQUAL(65535, testClient.holdingRegisterRead(1, 65535));
    TEST_ASSERT_FALSE(validWord({HOLDING_REGISTER, 65535, 2, readSensor}));
    TEST_ASSERT_FALSE(validWord({INPUT_REGISTER, 0, 0, readSensor}));
}

void test_float_conversion_utils() {
    Modbus::Logger::logln("\nTEST_FLOAT_CONVERSION_UTILS");

    // Test 1 : Conversion float vers registres et retour
    float originalValue = 123.456f;
    uint16_t registers[2];

    // Convertir float vers registres
    ModbusCodec::floatToRegisters(originalValue, registers);

    // Convertir registres vers float
    float convertedValue = ModbusCodec::registersToFloat(registers);

    // Vérifier que la valeur est identique (IEEE 754 exact)
    TEST_ASSERT_EQUAL_FLOAT_MESSAGE(originalValue, convertedValue, "Float conversion round-trip failed");

    // Test 2 : Cas particuliers
    float specialValues[] = {0.0f, -0.0f, 1.0f, -1.0f, 3.14159f, -999.999f};

    for (size_t i = 0; i < sizeof(specialValues) / sizeof(float); i++) {
        ModbusCodec::floatToRegisters(specialValues[i], registers);
        float result = ModbusCodec::registersToFloat(registers);
        TEST_ASSERT_EQUAL_FLOAT_MESSAGE(specialValues[i], result, "Special value conversion failed");
    }
}

void test_partial_multi_register_word_access() {
    Modbus::Logger::logln("\nTEST_PARTIAL_MULTI_REGISTER_WORD_ACCESS");

    const char* expectedErrMsg = "Illegal data address";
    int numRead;
    const char* errMsg;

    // Test 1: Try to read partial Word (registers 100-101) - MUST FAIL
    numRead = testClient.requestFrom(1, HOLDING_REGISTERS, 100, 2);
    errMsg = testClient.lastError();
    TEST_ASSERT_START();
    TEST_ASSERT_EQUAL_MESSAGE(0, numRead, "Partial multi-register Word read should fail");
    TEST_ASSERT_EQUAL_STRING(expectedErrMsg, errMsg);

    // Test 2: Try to read extending beyond Word (registers 102-105) - MUST FAIL
    numRead = testClient.requestFrom(1, HOLDING_REGISTERS, 102, 4);
    errMsg = testClient.lastError();
    TEST_ASSERT_START();
    TEST_ASSERT_EQUAL_MESSAGE(0, numRead, "Read extending beyond Word should fail");
    TEST_ASSERT_EQUAL_STRING(expectedErrMsg, errMsg);

    // Test 3: Try to read starting before Word (registers 99-101) - MUST FAIL
    numRead = testClient.requestFrom(1, HOLDING_REGISTERS, 99, 3);
    errMsg = testClient.lastError();
    TEST_ASSERT_START();
    TEST_ASSERT_EQUAL_MESSAGE(0, numRead, "Read starting before Word should fail");
    TEST_ASSERT_EQUAL_STRING(expectedErrMsg, errMsg);

    // Test 4: Complete Word read (registers 100-103) - MUST SUCCEED
    numRead = testClient.requestFrom(1, HOLDING_REGISTERS, 100, 4);
    TEST_ASSERT_START();
    TEST_ASSERT_EQUAL_MESSAGE(4, numRead, "Complete multi-register Word read should succeed");
    for (int i = 0; i < 4; i++) {
        TEST_ASSERT_EQUAL_MESSAGE(1000 + i, testClient.read(), "Incorrect multi-register Word value");
    }

    // Test 5: Try partial write (registers 100-101) - MUST FAIL
    TEST_ASSERT_START();
    TEST_ASSERT_EQUAL_MESSAGE(1, testClient.beginTransmission(1, HOLDING_REGISTERS, 100, 2),
        "beginTransmission should succeed");
    TEST_ASSERT_EQUAL_MESSAGE(1, testClient.write(999), "write should succeed");
    TEST_ASSERT_EQUAL_MESSAGE(1, testClient.write(888), "write should succeed");
    TEST_ASSERT_EQUAL_MESSAGE(0, testClient.endTransmission(),
        "Partial multi-register Word write should fail at endTransmission");
}

void test_runtime_set_slave_id() {
    Modbus::Logger::logln("\nTEST_RUNTIME_SET_SLAVE_ID");

    // Verify initial Slave ID
    TEST_ASSERT_EQUAL(1, server.getSlaveId());

    probe = 0xBEEF;
    // 1) Read at original Slave ID 1 -> should succeed
    int val = testClient.holdingRegisterRead(1, 500);
    TEST_ASSERT_START();
    TEST_ASSERT_EQUAL_MESSAGE(0xBEEF, val, "Read at original SlaveID=1 should succeed");

    // 2) Change Slave ID to 42
    TEST_ASSERT_TRUE(server.setSlaveId(42));
    TEST_ASSERT_EQUAL(42, server.getSlaveId());
    vTaskDelay(pdMS_TO_TICKS(50)); // Let the bus settle

    // 3) Read at old Slave ID 1 -> should timeout (no response)
    val = testClient.holdingRegisterRead(1, 500);
    TEST_ASSERT_START();
    TEST_ASSERT_EQUAL_MESSAGE(-1, val, "Read at old SlaveID=1 should fail (no response)");

    // 4) Read at new Slave ID 42 -> should succeed
    val = testClient.holdingRegisterRead(42, 500);
    TEST_ASSERT_START();
    TEST_ASSERT_EQUAL_MESSAGE(0xBEEF, val, "Read at new SlaveID=42 should succeed");

    // 5) Restore original Slave ID for subsequent tests
    TEST_ASSERT_TRUE(server.setSlaveId(1));
    TEST_ASSERT_EQUAL(1, server.getSlaveId());
}

// ===================================================================================
// MALFORMED REQUESTS
// A request received without communication error (valid CRC) but that can't be handled
// must be answered with an exception (Modbus spec), only if addressed to us and not a
// broadcast. They used to be dropped silently.
// ===================================================================================

static uint16_t rtuCrc(const uint8_t* data, size_t len) {
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (int b = 0; b < 8; b++) crc = (crc & 1) ? (crc >> 1) ^ 0xA001 : (crc >> 1);
    }
    return crc;
}

struct MalformedRtuCase {
    const char* name;
    uint8_t slaveId;
    uint8_t pdu[12];
    uint8_t pduLen;
    uint8_t expectedFc;  // 0 = no response expected
    uint8_t expectedEc;
};

static const MalformedRtuCase MALFORMED_RTU_CASES[] = {
    { "zero function",             1, {0x00, 0x00}, 2, 0, 0 },
    { "zero exception function",   1, {0x80, 0x01}, 2, 0, 0 },
    { "unsupported FC 0x2B",        1, {0x2B, 0x0E, 0x01, 0x00}, 4,                          0xAB, 0x01 },
    { "request FC with bit 7 set",  1, {0x83, 0x00, 0x00, 0x00, 0x01}, 5,                    0x83, 0x01 },
    { "request FC 0x83, 2-byte PDU", 1, {0x83, 0x00}, 2,                                   0x83, 0x01 },
    { "FC03 quantity 126",          1, {0x03, 0x00, 0x00, 0x00, 0x7E}, 5,                    0x83, 0x03 },
    { "FC05 value not 0/FF00",      1, {0x05, 0x00, 0x00, 0x12, 0x34}, 5,                    0x85, 0x03 },
    { "FC16 byte count mismatch",   1, {0x10, 0x00, 0x00, 0x00, 0x02, 0x03, 0x00, 0x01, 0x00}, 9, 0x90, 0x03 },
    { "other slave, unsupported FC", 7, {0x2B, 0x0E, 0x01, 0x00}, 4,                         0, 0 }, // No server with ID 7 (gap test server uses ID 2)
    { "broadcast, FC16 malformed",  0, {0x10, 0x00, 0x00, 0x00, 0x02, 0x03, 0x00, 0x01, 0x00}, 9, 0, 0 },
};

void test_malformed_requests_exceptions() {
    Modbus::Logger::logln("\nTEST_MALFORMED_REQUESTS_EXCEPTIONS");

    for (const auto& c : MALFORMED_RTU_CASES) {
        uint8_t raw[1 + sizeof(c.pdu) + 2];
        raw[0] = c.slaveId;
        memcpy(raw + 1, c.pdu, c.pduLen);
        uint16_t crc = rtuCrc(raw, 1 + c.pduLen);
        raw[1 + c.pduLen] = crc & 0xFF;
        raw[2 + c.pduLen] = crc >> 8;
        agent.clear();
        Modbus::ByteBuffer frame(static_cast<const uint8_t*>(raw), 3 + c.pduLen);
        agent.send(frame);

        Bytes resp;
        uint32_t t0 = millis();
        while (millis() - t0 < (c.expectedFc ? 1000u : 300u)) {
            agent.poll();
            if (agent.hasData()) { resp = agent.fetch(); break; }
            vTaskDelay(pdMS_TO_TICKS(1));
        }
        Modbus::Logger::logf("  %s: %u byte(s)\n", c.name, (unsigned)resp.size());

        TEST_ASSERT_START();
        if (c.expectedFc == 0) {
            if (!resp.empty()) {
                char msg[96];
                int n = snprintf(msg, sizeof(msg), "%s: unexpected response", c.name);
                for (size_t i = 0; i < resp.size() && n < (int)sizeof(msg) - 4; i++) n += snprintf(msg + n, sizeof(msg) - n, " %02X", resp[i]);
                TEST_FAIL_MESSAGE(msg);
            }
        } else {
            TEST_ASSERT_EQUAL_MESSAGE(5, resp.size(), c.name);
            TEST_ASSERT_EQUAL_HEX8_MESSAGE(c.slaveId, resp[0], c.name);
            TEST_ASSERT_EQUAL_HEX8_MESSAGE(c.expectedFc, resp[1], c.name);
            TEST_ASSERT_EQUAL_HEX8_MESSAGE(c.expectedEc, resp[2], c.name);
        }
    }
}

// Invalid responses stay off the wire. The next valid reply owns the TX buffer.
void test_unencodable_response_is_silent() {
    Modbus::Logger::logln("\nTEST_UNENCODABLE_RESPONSE_IS_SILENT");

    using Interface = ModbusInterface::IInterface;
    static std::atomic<Interface::Result> queued, duplicate;
    static bool callbackSet = false;
    if (!callbackSet) {
        const auto result = rtu.setRcvCallback([](const Modbus::Frame& request, uint32_t exchangeId, void* /*ctx*/) {
            if (request.slaveId != 9) return;
            Modbus::Frame response;
            response.clear();
            response.type = Modbus::RESPONSE;
            response.fc = request.fc;
            response.slaveId = request.slaveId;
            response.regAddress = request.regAddress;
            response.regCount = request.regAddress == 0 ? 0 : 1;
            response.data[0] = 0xA55A;
            queued = rtu.sendFrame(response, exchangeId);
            if (response.regCount) {
                response.data[0] = 0;
                duplicate = rtu.sendFrame(response, exchangeId);
            }
        }, nullptr);
        TEST_ASSERT_EQUAL(Interface::SUCCESS, result);
        callbackSet = true;
    }

    for (uint8_t addr : {0, 1}) {
        queued = duplicate = Interface::NODATA;
        uint8_t raw[8] = { 9, 0x03, 0, addr, 0, 1 };
        const uint16_t crc = rtuCrc(raw, 6);
        raw[6] = crc & 0xFF;
        raw[7] = crc >> 8;
        agent.clear();
        agent.send(Modbus::ByteBuffer(static_cast<const uint8_t*>(raw), sizeof(raw)));
        Bytes resp;
        uint32_t t0 = millis();
        while (millis() - t0 < (addr ? 1000 : 200)) {
            agent.poll();
            if (agent.hasData()) { resp = agent.fetch(); break; }
            vTaskDelay(pdMS_TO_TICKS(1));
        }
        TEST_ASSERT_START();
        if (!addr) {
            TEST_ASSERT_EQUAL(Interface::ERR_INVALID_FRAME, queued.load());
            TEST_ASSERT_EQUAL(0, resp.size());
        } else {
            TEST_ASSERT_EQUAL(Interface::SUCCESS, queued.load());
            TEST_ASSERT_EQUAL(Interface::ERR_BUSY, duplicate.load());
            TEST_ASSERT_EQUAL(7, resp.size());
            TEST_ASSERT_EQUAL_HEX8(0xA5, resp[3]);
            TEST_ASSERT_EQUAL_HEX8(0x5A, resp[4]);
        }
    }
}

// A frame longer than the RX buffer (256 bytes) is dropped whole: none of its bytes
// may be read as the start of the next request.
void test_oversized_frame_recovery() {
    Modbus::Logger::logln("\nTEST_OVERSIZED_FRAME_RECOVERY");

    probe = 0x1234;
    uint8_t junk[300];
    for (size_t i = 0; i < sizeof(junk); i++) junk[i] = static_cast<uint8_t>(i);
    agent.clear();
    agent.send(Modbus::ByteBuffer(static_cast<const uint8_t*>(junk), sizeof(junk)));
    vTaskDelay(pdMS_TO_TICKS(50)); // Silence: the junk frame is over

    for (int i = 0; i < 2; i++) {
        int val = testClient.holdingRegisterRead(1, 500);
        TEST_ASSERT_START();
        TEST_ASSERT_EQUAL_HEX16_MESSAGE(0x1234, val, "request after an oversized frame not answered");
    }
}

void setup() {
    // Debug port
    Serial.setTxBufferSize(2048);
    Serial.setRxBufferSize(2048);
    Serial.begin(115200);
    vTaskDelay(pdMS_TO_TICKS(1000));

    // ModbusTestClient init
    EZM_SERIAL.begin(UART_BAUD_RATE, SERIAL_8N1, EZM_RX, EZM_TX);
    vTaskDelay(pdMS_TO_TICKS(50));
    flushSerialBuffer(EZM_SERIAL);

    Modbus::Logger::logln("[setup] Initializing EzmUart...");
    esp_err_t uart_init_res = ezm_uart.begin();
    if (uart_init_res != ESP_OK) {
        Modbus::Logger::logln("[setup] EzmUart initialization failed)");
        return;
    }
    Modbus::Logger::logln("[setup] EzmUart initialized.");

    Modbus::Logger::logln("[setup] Initializing RTU interface...");
    auto ifcInitRes = rtu.begin();
    if (ifcInitRes != ModbusInterface::IInterface::SUCCESS) {
        Modbus::Logger::logln("[setup] EZModbus RTU interface initialization failed");
        return;
    }
    Modbus::Logger::logln("[setup] EZModbus RTU interface initialized.");


    UNITY_BEGIN();
    RUN_TEST(start_servers);
    RUN_TEST(single_reads_and_writes);
    RUN_TEST(multiple_reads_and_writes);
    RUN_TEST(strict_map_rejects_missing_addresses);
    RUN_TEST(test_partial_multi_register_word_access);
    RUN_TEST(grouped_read_and_write);
    RUN_TEST(gap_handling);
    RUN_TEST(address_boundaries);
    RUN_TEST(test_float_conversion_utils);
    RUN_TEST(test_malformed_requests_exceptions);
    RUN_TEST(test_unencodable_response_is_silent);
    RUN_TEST(test_oversized_frame_recovery);
    RUN_TEST(test_runtime_set_slave_id);
    UNITY_END();
}

void loop() { delay(1000); }
