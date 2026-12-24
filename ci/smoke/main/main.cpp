/**
 * @file main.cpp
 * @brief EZModbus ESP-IDF smoke test: clients, server & bridge wired together on one chip
 *
 *   tcpDirect (TCP client) ──127.0.0.1:5020──> tcpSlave ─┐
 *                                                         ├─> server (slave ID 1)
 *   tcpGw (TCP client) ──127.0.0.1:5021──> bridge         │
 *                            └─> rtuMaster ══UART══> rtuSlave
 *
 * Self-checking: prints "SMOKE PASS" or "SMOKE FAIL" once done (ci/smoke.sh waits for it).
 * Wiring: cross-connect the two UARTs (see the pin map below).
 */

#include <stdio.h>
#include <string.h>
#include <atomic>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_netif.h"
#include "esp_system.h"
#include "esp_idf_version.h"
#include "EZModbus.h"

using UART         = ModbusHAL::UART;
using TCP          = ModbusHAL::TCP;
using ModbusRTU    = ModbusInterface::RTU;
using ModbusTCP    = ModbusInterface::TCP;
using ModbusClient = Modbus::Client;
using ModbusServer = Modbus::Server;
using ModbusBridge = Modbus::Bridge;

// ===================================================================================
// PIN MAP (two UARTs cross-wired: MASTER_TX -> SLAVE_RX, SLAVE_TX -> MASTER_RX)
// ===================================================================================

#if defined(CONFIG_IDF_TARGET_ESP32S3) // Seeed XIAO ESP32-S3 (same jumpers as the PlatformIO suites)
    #define MASTER_UART UART_NUM_1
    #define MASTER_RX   GPIO_NUM_6
    #define MASTER_TX   GPIO_NUM_43
    #define SLAVE_UART  UART_NUM_2
    #define SLAVE_RX    GPIO_NUM_44
    #define SLAVE_TX    GPIO_NUM_7
#elif defined(CONFIG_IDF_TARGET_ESP32C6) // HP UART1 <-> LP-UART (same jumpers as the PlatformIO suites)
    #define MASTER_UART UART_NUM_1
    #define MASTER_RX   GPIO_NUM_22
    #define MASTER_TX   GPIO_NUM_21
    #define SLAVE_UART  LP_UART_NUM_0
    #define SLAVE_RX    GPIO_NUM_4
    #define SLAVE_TX    GPIO_NUM_5
#elif defined(CONFIG_IDF_TARGET_ESP32P4)
    #define MASTER_UART UART_NUM_1
    #define MASTER_RX   GPIO_NUM_6
    #define MASTER_TX   GPIO_NUM_43
    #define SLAVE_UART  UART_NUM_2
    #define SLAVE_RX    GPIO_NUM_44
    #define SLAVE_TX    GPIO_NUM_7
#else // ESP32 & others with a 3rd UART, avoiding flash-bound pins
    #define MASTER_UART UART_NUM_1
    #define MASTER_RX   GPIO_NUM_18
    #define MASTER_TX   GPIO_NUM_19
    #define SLAVE_UART  UART_NUM_2
    #define SLAVE_RX    GPIO_NUM_16
    #define SLAVE_TX    GPIO_NUM_17
#endif

#define BAUD_RATE        115200
#define SLAVE_ID         1
#define UNKNOWN_SLAVE_ID 9
#define DIRECT_PORT      5020
#define GATEWAY_PORT     5021
#define LOOPBACK_IP      "127.0.0.1"

#define DIRECT_TIMEOUT_MS  500  // tcpDirect client timeout (the slow Word outlasts it)
#define SLOW_HANDLER_MS    800
#define BRIDGE_TIMEOUT_MS  300
#define GATEWAY_TIMEOUT_MS 1500 // tcpGw client timeout (outlasts the bridge timeout)

// ===================================================================================
// INSTANCES
// ===================================================================================

UART uartMaster({ .uartNum = MASTER_UART, .baud = BAUD_RATE, .config = UART::CONFIG_8N1,
                  .rxPin = MASTER_RX, .txPin = MASTER_TX, .dePin = GPIO_NUM_NC });
UART uartSlave ({ .uartNum = SLAVE_UART,  .baud = BAUD_RATE, .config = UART::CONFIG_8N1,
                  .rxPin = SLAVE_RX,  .txPin = SLAVE_TX,  .dePin = GPIO_NUM_NC });
ModbusRTU rtuMaster(uartMaster, Modbus::CLIENT, BRIDGE_TIMEOUT_MS);
ModbusRTU rtuSlave(uartSlave, Modbus::SERVER);

TCP halDirectSrv(DIRECT_PORT);
TCP halGatewaySrv(GATEWAY_PORT);
TCP halDirectCli(LOOPBACK_IP, DIRECT_PORT);
TCP halGatewayCli(LOOPBACK_IP, GATEWAY_PORT);
ModbusTCP tcpSlave(halDirectSrv, Modbus::SERVER);
ModbusTCP tcpBridgeSlave(halGatewaySrv, Modbus::SERVER);
ModbusTCP tcpDirectMaster(halDirectCli, Modbus::CLIENT);
ModbusTCP tcpGatewayMaster(halGatewayCli, Modbus::CLIENT);

// Server data
#define NB_COILS 64
#define NB_DI    16
#define NB_HR    125
#define NB_IR    10
#define HR32_ADDR 200 // 2-register Word behind handlers
#define SLOW_ADDR 300 // Input register whose handler outlasts the tcpDirect timeout
std::atomic<bool> coils[NB_COILS];
std::atomic<bool> dis[NB_DI];
std::atomic<uint16_t> hrs[NB_HR];
std::atomic<uint16_t> irs[NB_IR];
std::atomic<uint32_t> hr32{0};
std::atomic<uint16_t> extra{77};

Modbus::WordStore<NB_COILS + NB_DI + NB_HR + NB_IR + 3> store; // +2-register Word, slow Word, extra cell
ModbusServer server({ &rtuSlave, &tcpSlave }, store, SLAVE_ID);
ModbusBridge bridge(tcpBridgeSlave, rtuMaster);
ModbusClient tcpDirect(tcpDirectMaster, DIRECT_TIMEOUT_MS);
ModbusClient tcpGw(tcpGatewayMaster, GATEWAY_TIMEOUT_MS);

// ===================================================================================
// CHECK HELPERS
// ===================================================================================

static int nbChecks = 0;
static int nbFails = 0;

#define CHECK(cond, fmt, ...) do {                                              \
    nbChecks++;                                                                 \
    if (!(cond)) {                                                              \
        nbFails++;                                                              \
        printf("  [FAIL] %s:%d " fmt "\n", __func__, __LINE__, ##__VA_ARGS__);  \
    }                                                                           \
} while (0)

// A request that went through and got a regular (non-exception) answer
#define CHECK_OK(res, exc, what) \
    CHECK((res) == ModbusClient::SUCCESS && (exc) == Modbus::NULL_EXCEPTION, \
          "%s: %s / exception 0x%02X", what, ModbusClient::toString(res), (unsigned)(exc))

#define CHECK_EXC(res, exc, expected, what) \
    CHECK((res) == ModbusClient::ERR_EXCEPTION && (exc) == (expected), \
          "%s: %s / exception 0x%02X (expected 0x%02X)", what, ModbusClient::toString(res), (unsigned)(exc), (unsigned)(expected))

static void section(const char* name) { printf("-- %s\n", name); }

// ===================================================================================
// SERVER SETUP
// ===================================================================================

static Modbus::ExceptionCode readHr32(const Modbus::Word& word, uint16_t* out, const Modbus::RequestInfo&) {
    const uint32_t v = *word.ctx<std::atomic<uint32_t>>();
    out[0] = (uint16_t)(v >> 16);
    out[1] = (uint16_t)(v & 0xFFFF);
    return Modbus::NULL_EXCEPTION;
}

static Modbus::ExceptionCode writeHr32(const Modbus::Word& word, const uint16_t* in, const Modbus::RequestInfo&) {
    *word.ctx<std::atomic<uint32_t>>() = ((uint32_t)in[0] << 16) | in[1];
    return Modbus::NULL_EXCEPTION;
}

static Modbus::ExceptionCode readSlow(const Modbus::Word&, uint16_t* out, const Modbus::RequestInfo&) {
    vTaskDelay(pdMS_TO_TICKS(SLOW_HANDLER_MS));
    out[0] = 0x5A5A;
    return Modbus::NULL_EXCEPTION;
}

static bool setupServer() {
    for (uint16_t i = 0; i < NB_COILS; ++i) {
        coils[i] = i % 3 == 0;
        if (store.add({Modbus::COIL, i, coils[i]}) != ModbusServer::SUCCESS) return false;
    }
    for (uint16_t i = 0; i < NB_HR; ++i) {
        hrs[i] = 10 + i;
        if (store.add({Modbus::HOLDING_REGISTER, i, hrs[i]}) != ModbusServer::SUCCESS) return false;
    }
    for (uint16_t i = 0; i < NB_DI; ++i) {
        dis[i] = i % 2;
        if (store.add({Modbus::DISCRETE_INPUT, i, dis[i]}) != ModbusServer::SUCCESS) return false;
    }
    for (uint16_t i = 0; i < NB_IR; ++i) {
        irs[i] = 1000 + i;
        if (store.add({Modbus::INPUT_REGISTER, i, irs[i]}) != ModbusServer::SUCCESS) return false;
    }
    return store.add({Modbus::HOLDING_REGISTER, HR32_ADDR, 2, readHr32, writeHr32, &hr32}) == ModbusServer::SUCCESS &&
           store.add({Modbus::INPUT_REGISTER, SLOW_ADDR, 1, readSlow}) == ModbusServer::SUCCESS &&
           store.add({Modbus::HOLDING_REGISTER, 400, extra}) == ModbusServer::SUCCESS;
}

static void testStore() {
    section("word store");
#ifndef CONFIG_HEAP_ABORT_WHEN_ALLOCATION_FAILS
    // Exercise a real allocation failure with C++ exceptions disabled. The
    // byte count fits size_t but exceeds the available RAM on both boards.
    Modbus::WordStore oversized(64u * 1024 * 1024 / sizeof(Modbus::Word));
    CHECK(oversized.freeze() == ModbusServer::ERR_NO_MEMORY, "store allocation failure");
#endif
    const auto res = store.add({Modbus::HOLDING_REGISTER, 401, extra});
    CHECK(res == ModbusServer::ERR_WORD_FROZEN, "frozen store: %s", ModbusServer::toString(res));
    extra = 78;
    uint16_t v = 0;
    Modbus::ExceptionCode exc;
    ModbusClient::Result rd = tcpDirect.read(SLAVE_ID, Modbus::HOLDING_REGISTER, 400, 1, &v, &exc);
    CHECK_OK(rd, exc, "read updated cell");
    CHECK(v == 78, "updated cell: %u", v);
}

// ===================================================================================
// SCENARIOS (run against both paths: direct TCP & TCP -> bridge -> RTU)
// ===================================================================================

static void testReadWrite(ModbusClient& c, const char* path) {
    printf("-- read / write (%s)\n", path);
    Modbus::ExceptionCode exc;
    ModbusClient::Result res;

    // Reads: every register type, single & full-range
    uint16_t regs[NB_HR];
    bool bits[NB_COILS];
    res = c.read(SLAVE_ID, Modbus::COIL, 0, NB_COILS, bits, &exc);
    CHECK_OK(res, exc, "read coils");
    for (int i = 0; i < NB_COILS; i++) CHECK(bits[i] == (coils[i] != 0), "coil %d", i);

    res = c.read(SLAVE_ID, Modbus::DISCRETE_INPUT, 0, NB_DI, bits, &exc);
    CHECK_OK(res, exc, "read discrete inputs");
    for (int i = 0; i < NB_DI; i++) CHECK(bits[i] == (dis[i] != 0), "discrete input %d", i);

    res = c.read(SLAVE_ID, Modbus::HOLDING_REGISTER, 0, NB_HR, regs, &exc); // 125 registers: longest frame
    CHECK_OK(res, exc, "read 125 holding registers");
    for (int i = 0; i < NB_HR; i++) CHECK(regs[i] == hrs[i].load(), "holding register %d: %u != %u", i, regs[i], hrs[i].load());

    res = c.read(SLAVE_ID, Modbus::INPUT_REGISTER, 3, 1, regs, &exc);
    CHECK_OK(res, exc, "read input register");
    CHECK(regs[0] == 1003, "input register 3: %u", regs[0]);

    // Writes: single & multiple, coils & registers
    const bool one = true;
    res = c.write(SLAVE_ID, Modbus::COIL, 1, 1, &one, &exc);
    CHECK_OK(res, exc, "write coil");
    CHECK(coils[1] != 0, "coil 1 not set");

    bool pattern[20];
    for (int i = 0; i < 20; i++) pattern[i] = (i % 2 == 0);
    res = c.write(SLAVE_ID, Modbus::COIL, 40, 20, pattern, &exc);
    CHECK_OK(res, exc, "write coils");
    for (int i = 0; i < 20; i++) CHECK((coils[40 + i] != 0) == pattern[i], "coil %d", 40 + i);

    const uint16_t single = 0xBEEF;
    res = c.write(SLAVE_ID, Modbus::HOLDING_REGISTER, 5, 1, &single, &exc);
    CHECK_OK(res, exc, "write register");
    CHECK(hrs[5].load() == 0xBEEF, "holding register 5: 0x%04X", hrs[5].load());

    for (int i = 0; i < 123; i++) regs[i] = (uint16_t)(0x1000 + i); // 123 registers: max write
    res = c.write(SLAVE_ID, Modbus::HOLDING_REGISTER, 2, 123, regs, &exc);
    CHECK_OK(res, exc, "write 123 registers");
    for (int i = 0; i < 123; i++) CHECK(hrs[2 + i].load() == 0x1000 + i, "holding register %d", 2 + i);

    // Multi-register Word behind handlers, raw Frame API
    Modbus::Frame req = { .type = Modbus::REQUEST, .fc = Modbus::WRITE_MULTIPLE_REGISTERS,
                          .slaveId = SLAVE_ID, .regAddress = HR32_ADDR };
    if (!req.setRegisters({ 0x1234, 0x5678 })) { CHECK(false, "build register request"); return; }
    Modbus::Frame rsp;
    res = c.sendRequest(req, rsp);
    CHECK_OK(res, rsp.exceptionCode, "write 32-bit Word");
    CHECK(hr32 == 0x12345678, "32-bit Word: 0x%08lX", (unsigned long)hr32);

    res = c.read(SLAVE_ID, Modbus::HOLDING_REGISTER, HR32_ADDR + 1, 1, regs, &exc); // Inside the Word
    CHECK_EXC(res, exc, Modbus::ILLEGAL_DATA_ADDRESS, "read inside a Word");

    // Exceptions
    res = c.read(SLAVE_ID, Modbus::HOLDING_REGISTER, 1000, 1, regs, &exc);
    CHECK_EXC(res, exc, Modbus::ILLEGAL_DATA_ADDRESS, "read undefined register");
    req = { .type = Modbus::REQUEST, .fc = Modbus::WRITE_REGISTER, .slaveId = SLAVE_ID, .regAddress = 1000 };
    if (!req.setRegisters({ 1 })) { CHECK(false, "build register request"); return; }
    res = c.sendRequest(req, rsp);
    CHECK(res == ModbusClient::SUCCESS && rsp.exceptionCode == Modbus::ILLEGAL_DATA_ADDRESS,
          "raw write exception: %s / 0x%02X", ModbusClient::toString(res), (unsigned)rsp.exceptionCode);
}

// A runnable task at the same priority can defer a FIFO refill until the
// next tick. At 100 Hz this is longer than the RTU inter-frame silence.
static std::atomic<bool> loadActive{false};

static void competeForCpu(void*) {
    while (loadActive.load()) {
        const auto start = xTaskGetTickCount();
        while (loadActive.load() && xTaskGetTickCount() - start < pdMS_TO_TICKS(500)) {
            // Stay runnable. Periodically leave time for the idle watchdog.
        }
        vTaskDelay(2);
    }
    vTaskDelete(nullptr);
}

static void testLongRtuFramesUnderLoad() {
    section("long RTU frames under CPU load");
    ModbusClient local(rtuMaster);
    const auto init = local.begin();
    CHECK(init == ModbusClient::SUCCESS, "RTU client init");
    if (init != ModbusClient::SUCCESS) return;
    uint16_t words[125]{};
    loadActive = true;
    const auto started = xTaskCreate(competeForCpu, "rtuLoad", 2048, nullptr,
                                     uxTaskPriorityGet(rtuMaster.getRxTxTaskHandle()), nullptr);
    CHECK(started == pdPASS, "CPU load task creation");
    for (unsigned round = 1; round <= 6; ++round) {
        for (unsigned i = 0; i < 123; ++i) words[i] = (round << 8) | i;
        auto result = local.write(SLAVE_ID, Modbus::HOLDING_REGISTER, 0, 123, words);
        CHECK(result == ModbusClient::SUCCESS, "FC16 under load (%s)", ModbusClient::toString(result));
        memset(words, 0, sizeof(words));
        result = local.read(SLAVE_ID, Modbus::HOLDING_REGISTER, 0, 125, words);
        CHECK(result == ModbusClient::SUCCESS, "FC03 under load (%s)", ModbusClient::toString(result));
        if (result != ModbusClient::SUCCESS) continue;
        bool valid = true;
        for (unsigned i = 0; i < 123; ++i) valid &= words[i] == ((round << 8) | i);
        CHECK(valid, "wrong FC16/FC03 data under load");
    }
    loadActive = false;
}

static void testTypes(ModbusClient& c) {
    section("Client buffers and explicit Frame conversions");
    Modbus::ExceptionCode exc;
    const uint16_t coilsIn[] = {0, 1, 65535};
    bool coilsOut[3]{};
    auto res = c.write(SLAVE_ID, Modbus::COIL, 50, 3, coilsIn, &exc);
    CHECK_OK(res, exc, "uint16_t coils");
    res = c.read(SLAVE_ID, Modbus::COIL, 50, 3, coilsOut, &exc);
    CHECK_OK(res, exc, "bool coils");
    CHECK(!coilsOut[0] && coilsOut[1] && coilsOut[2], "nonzero coils");

    Modbus::Frame words;
    words.regCount = 3;
    CHECK(words.setInt16(-5, 0) == 1 && words.setFloat(12.5f, 1) == 2, "encode values");
    res = c.write(SLAVE_ID, Modbus::HOLDING_REGISTER, 50, 3, words.data.data(), &exc);
    CHECK_OK(res, exc, "write words");
    CHECK(hrs[50].load() == 0xfffb && hrs[51].load() == 0x4148 && hrs[52].load() == 0, "wire words");
    words.data.fill(0);
    res = c.read(SLAVE_ID, Modbus::HOLDING_REGISTER, 50, 3, words.data.data(), &exc);
    CHECK_OK(res, exc, "read words");
    int16_t signedValue{};
    float realValue{};
    CHECK(words.getInt16(signedValue, 0) && signedValue == -5, "signed register");
    CHECK(words.getFloat(realValue, 1) && realValue == 12.5f, "float register pair");
}

static SemaphoreHandle_t asyncDone;
static StaticSemaphore_t asyncDoneBuf;
static ModbusClient::Result asyncResult;
static uint16_t asyncValue;

static void testAsync(ModbusClient& c, const char* path) {
    printf("-- async request (%s)\n", path);
    Modbus::Frame req = { .type = Modbus::REQUEST, .fc = Modbus::READ_INPUT_REGISTERS,
                          .slaveId = SLAVE_ID, .regAddress = 7, .regCount = 1 };
    asyncResult = ModbusClient::PENDING;
    ModbusClient::Result res = c.sendRequest(req, [](ModbusClient::Result r, const Modbus::Frame* rsp, void*) {
        asyncResult = r;
        asyncValue = rsp ? rsp->getRegister(0) : 0;
        xSemaphoreGive(asyncDone);
    });
    CHECK(res == ModbusClient::SUCCESS, "async send: %s", ModbusClient::toString(res));
    CHECK(xSemaphoreTake(asyncDone, pdMS_TO_TICKS(3000)) == pdTRUE, "async callback never called");
    CHECK(asyncResult == ModbusClient::SUCCESS && asyncValue == 1007, "async: %s / %u", ModbusClient::toString(asyncResult), asyncValue);
}

// Client timeout on a slow Word, late answer dropped, next request answered
static void testDirectTimeout() {
    section("client timeout & recovery (direct)");
    uint16_t v = 0;
    Modbus::ExceptionCode exc;
    ModbusClient::Result res = tcpDirect.read(SLAVE_ID, Modbus::INPUT_REGISTER, SLOW_ADDR, 1, &v, &exc);
    CHECK(res == ModbusClient::ERR_WAIT_TIMEOUT, "slow Word: %s", ModbusClient::toString(res));
    vTaskDelay(pdMS_TO_TICKS(SLOW_HANDLER_MS)); // Let the late answer arrive
    res = tcpDirect.read(SLAVE_ID, Modbus::INPUT_REGISTER, 2, 1, &v, &exc);
    CHECK_OK(res, exc, "after timeout");
    CHECK(v == 1002, "after timeout: got %u (late answer taken?)", v);
}

// Silent RTU slave behind the bridge, then slave ID change
static void testGatewayTimeout() {
    section("bridge timeout & recovery, slave ID change (RTU)");
    uint16_t v = 0;
    Modbus::ExceptionCode exc;
    ModbusClient::Result res = tcpGw.read(UNKNOWN_SLAVE_ID, Modbus::INPUT_REGISTER, 2, 1, &v, &exc);
    CHECK_EXC(res, exc, Modbus::GATEWAY_TARGET_DEVICE_FAILED_TO_RESPOND, "unknown slave");
    res = tcpGw.read(SLAVE_ID, Modbus::INPUT_REGISTER, 2, 1, &v, &exc);
    CHECK_OK(res, exc, "after bridge timeout");
    CHECK(v == 1002, "after bridge timeout: got %u", v);

    server.setSlaveId(2);
    res = tcpGw.read(SLAVE_ID, Modbus::INPUT_REGISTER, 2, 1, &v, &exc);
    CHECK_EXC(res, exc, Modbus::GATEWAY_TARGET_DEVICE_FAILED_TO_RESPOND, "old slave ID");
    res = tcpGw.read(2, Modbus::INPUT_REGISTER, 2, 1, &v, &exc);
    CHECK_OK(res, exc, "new slave ID");
    server.setSlaveId(SLAVE_ID);
}

// Both clients hammer the server at once (one per interface)
#define BURST_ITER 100
struct BurstCtx { ModbusClient* client; uint16_t addr; int errors; char firstError[64]; };

// Static: a burst task still running after the wait gave up (even once app_main returned) finds
// a valid context & completion semaphore
static BurstCtx burstA, burstB;
static StaticSemaphore_t burstDoneBuf;
static SemaphoreHandle_t burstDone;

static void burstError(BurstCtx* ctx, uint16_t i, const char* step, ModbusClient::Result res, Modbus::ExceptionCode exc) {
    if (ctx->errors++ == 0) {
        snprintf(ctx->firstError, sizeof(ctx->firstError), "#%u %s: %s / 0x%02X", i, step, ModbusClient::toString(res), (unsigned)exc);
    }
}

static void burstTask(void* arg) {
    BurstCtx* ctx = static_cast<BurstCtx*>(arg);
    for (uint16_t i = 1; i <= BURST_ITER; i++) {
        Modbus::ExceptionCode exc = Modbus::NULL_EXCEPTION;
        uint16_t back = 0;
        ModbusClient::Result res = ctx->client->write(SLAVE_ID, Modbus::HOLDING_REGISTER, ctx->addr, 1, &i, &exc);
        if (res != ModbusClient::SUCCESS || exc != Modbus::NULL_EXCEPTION) { burstError(ctx, i, "write", res, exc); continue; }
        res = ctx->client->read(SLAVE_ID, Modbus::HOLDING_REGISTER, ctx->addr, 1, &back, &exc);
        if (res != ModbusClient::SUCCESS || exc != Modbus::NULL_EXCEPTION) { burstError(ctx, i, "read", res, exc); continue; }
        if (back != i) burstError(ctx, i, "read value", res, exc);
    }
    xSemaphoreGive(burstDone);
    vTaskDelete(nullptr);
}

static void testBurst() {
    section("concurrent burst (both interfaces)");
    BurstCtx& a = burstA;
    BurstCtx& b = burstB;
    a = { &tcpDirect, 100, 0, "" };
    b = { &tcpGw, 101, 0, "" };
    burstDone = xSemaphoreCreateCountingStatic(2, 0, &burstDoneBuf);
    const TickType_t start = xTaskGetTickCount();
    int started = 0;
    started += xTaskCreate(burstTask, "burstA", 4096, &a, 5, nullptr) == pdPASS;
    started += xTaskCreate(burstTask, "burstB", 4096, &b, 5, nullptr) == pdPASS;
    CHECK(started == 2, "burst task creation failed");
    int done = 0;
    while (done < started && xSemaphoreTake(burstDone, pdMS_TO_TICKS(30000)) == pdTRUE) done++;
    CHECK(done == started, "burst tasks didn't finish");
    if (done < started) return; // A task still running may write its results
    CHECK(a.errors == 0, "direct: %d errors, first %s", a.errors, a.firstError);
    CHECK(b.errors == 0, "gateway: %d errors, first %s", b.errors, b.firstError);
    CHECK(hrs[100].load() == BURST_ITER && hrs[101].load() == BURST_ITER, "burst final values: %u %u", hrs[100].load(), hrs[101].load());
    printf("   %d x 2 transactions per client in %lu ms\n", BURST_ITER, (unsigned long)pdTICKS_TO_MS(xTaskGetTickCount() - start));
}

// ===================================================================================
// MAIN
// ===================================================================================

static bool waitReady(ModbusClient& c) {
    for (int i = 0; i < 50 && !c.isReady(); i++) vTaskDelay(pdMS_TO_TICKS(100));
    return c.isReady();
}

#define INIT(expr, ok) do { if ((expr) != (ok)) { printf("SMOKE FAIL: init %s\n", #expr); return; } } while (0)

extern "C" void app_main(void) {
    vTaskDelay(pdMS_TO_TICKS(1500)); // Let the host (re)open the console
    printf("SMOKE START idf=%s target=%s\n", esp_get_idf_version(), CONFIG_IDF_TARGET);
    asyncDone = xSemaphoreCreateBinaryStatic(&asyncDoneBuf);

    INIT(esp_netif_init(), ESP_OK); // lwIP stack, no network interface needed for 127.0.0.1
    INIT(uartMaster.begin(), ESP_OK);
    INIT(uartSlave.begin(), ESP_OK);
    INIT(halDirectSrv.begin(), true);
    INIT(halGatewaySrv.begin(), true);
    INIT(halDirectCli.begin(), true);
    INIT(halGatewayCli.begin(), true);
    INIT(rtuMaster.begin(), ModbusRTU::SUCCESS);
    INIT(rtuSlave.begin(), ModbusRTU::SUCCESS);
    INIT(tcpSlave.begin(), ModbusTCP::SUCCESS);
    INIT(tcpBridgeSlave.begin(), ModbusTCP::SUCCESS);
    INIT(tcpDirectMaster.begin(), ModbusTCP::SUCCESS);
    INIT(tcpGatewayMaster.begin(), ModbusTCP::SUCCESS);
    INIT(setupServer(), true);
    INIT(server.begin(), ModbusServer::SUCCESS);
    INIT(bridge.begin(), ModbusBridge::SUCCESS);
    INIT(tcpDirect.begin(), ModbusClient::SUCCESS);
    INIT(tcpGw.begin(), ModbusClient::SUCCESS);
    INIT(waitReady(tcpDirect), true);
    INIT(waitReady(tcpGw), true);

    const uint32_t heapStart = esp_get_free_heap_size();
    const TickType_t start = xTaskGetTickCount();

    testStore();
    testReadWrite(tcpDirect, "direct TCP");
    testReadWrite(tcpGw, "TCP -> bridge -> RTU");
    testTypes(tcpDirect);
    testAsync(tcpDirect, "direct TCP");
    testAsync(tcpGw, "TCP -> bridge -> RTU");
    testDirectTimeout();
    testGatewayTimeout();
    // The optional description must work in debug builds.
    Modbus::Debug::LOG_FRAME(Modbus::Frame{});
    testLongRtuFramesUnderLoad();
    testBurst();

    printf("   unused stack (bytes) app=%lu RTU=%lu TCP=%lu\n",
           (unsigned long)uxTaskGetStackHighWaterMark(nullptr),
           (unsigned long)uxTaskGetStackHighWaterMark(rtuMaster.getRxTxTaskHandle()),
           (unsigned long)uxTaskGetStackHighWaterMark(tcpDirectMaster.getRxTxTaskHandle()));
    printf("   heap: %lu -> %lu bytes free (min %lu), %lu ms\n",
           (unsigned long)heapStart, (unsigned long)esp_get_free_heap_size(),
           (unsigned long)esp_get_minimum_free_heap_size(),
           (unsigned long)pdTICKS_TO_MS(xTaskGetTickCount() - start));
    if (nbFails == 0) printf("SMOKE PASS (%d checks)\n", nbChecks);
    else printf("SMOKE FAIL (%d of %d checks failed)\n", nbFails, nbChecks);
}
