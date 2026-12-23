/**
 * @file main.cpp
 * @brief Example using EZModbus for a Modbus RTU Server application
 */

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_random.h"
#include "driver/gpio.h"

#include "EZModbus.h"

// ===================================================================================
// LOG TAGS
// ===================================================================================

static const char *TAG_APP  = "RTU_SERVER_EX";
static const char *TAG_DATA = "DATA";


// ===================================================================================
// EZMODBUS ALIASES
// ===================================================================================

// Just for convenience
using UART          = ModbusHAL::UART;
using UARTConfig    = ModbusHAL::UART::Config;
using ModbusRTU     = ModbusInterface::RTU;
using ModbusServer  = Modbus::Server;


// ===================================================================================
// UART CONFIGURATION
// ===================================================================================

// UART configuration
UARTConfig uartCfg = {
    .uartNum = UART_NUM_1,
    .baud    = 9600,
    .config  = UART::CONFIG_8N1,
    .rxPin   = GPIO_NUM_16,
    .txPin   = GPIO_NUM_17,
    .dePin   = GPIO_NUM_5
};


// ===================================================================================
// MODBUS CONFIGURATION & INSTANCES
// ===================================================================================

// Server Slave ID configuration
#define DEMO_SLAVE_ID 1

// UART communication
UART uart(uartCfg);

// Modbus RTU interface
ModbusRTU interfaceRTU(uart, Modbus::SERVER);

// Register map for our example Modbus Server
namespace RegAddr {
    constexpr uint16_t SENSOR_TEMP     = 100; // Atomic cell
    constexpr uint16_t SENSOR_HUMIDITY = 101; // Atomic cell
    constexpr uint16_t CONFIG_SETPOINT = 200; // Single-reg handlers
    constexpr uint16_t CONFIG_MODE     = 201;
    constexpr uint16_t STATS_BLOCK     = 300; // 3 regs handler
    constexpr uint16_t FLOAT_VALUE     = 310; // 2 regs handler
    constexpr uint16_t TIMESTAMP       = 320; // 2 regs handler
    constexpr uint16_t STATUS_FLAGS    = 400; // Writable coil
    constexpr uint16_t ALARM_FLAGS     = 500; // Read-only bit
}

// Shared between the simulation and the interface task.
static std::atomic<uint16_t> temperature{250}, humidity{600}; // tenths
static std::atomic<bool> statusBit{true}, tempAlarm{false};
static std::atomic<uint32_t> uptime{0};
static std::atomic<uint32_t> extrema{(180u << 16) | 320u};

// Only handlers touch these values. The server serializes them.
static uint16_t setpoint = 220, mode = 1;
static float calibration = 3.14159f;

using Modbus::Word;
using Modbus::RequestInfo;
using Modbus::ExceptionCode;

static ExceptionCode readConfig(const Word& word, uint16_t* out, const RequestInfo&) {
    *out = *word.ctx<uint16_t>();
    return Modbus::NULL_EXCEPTION;
}

static ExceptionCode writeConfig(const Word& word, const uint16_t* in, const RequestInfo&) {
    if (word.startAddr == RegAddr::CONFIG_SETPOINT) {
        if (*in < 100 || *in > 400) return Modbus::ILLEGAL_DATA_VALUE;
    } else if (*in > 2) {
        return Modbus::ILLEGAL_DATA_VALUE;
    }
    *word.ctx<uint16_t>() = *in;
    return Modbus::NULL_EXCEPTION;
}

static ExceptionCode readStats(const Word&, uint16_t* out, const RequestInfo&) {
    const auto pair = extrema.load(); // Take a single snapshot of min and max.
    out[0] = pair >> 16;
    out[1] = uint16_t(pair);
    out[2] = (out[0] + out[1]) / 2;
    return Modbus::NULL_EXCEPTION;
}

static ExceptionCode readFloat(const Word&, uint16_t* out, const RequestInfo&) {
    ModbusCodec::floatToRegisters(calibration, out);
    return Modbus::NULL_EXCEPTION;
}

static ExceptionCode writeFloat(const Word&, const uint16_t* in, const RequestInfo&) {
    calibration = ModbusCodec::registersToFloat(in);
    return Modbus::NULL_EXCEPTION;
}

static ExceptionCode readUptime(const Word&, uint16_t* out, const RequestInfo&) {
    const auto seconds = uptime.load();
    out[0] = seconds >> 16;
    out[1] = uint16_t(seconds);
    return Modbus::NULL_EXCEPTION;
}

// Sort by register type first, then by address within each type.
static constexpr Word words[] = {
    {Modbus::COIL, RegAddr::STATUS_FLAGS, statusBit},
    {Modbus::DISCRETE_INPUT, RegAddr::ALARM_FLAGS, tempAlarm},
    {Modbus::HOLDING_REGISTER, RegAddr::CONFIG_SETPOINT, 1, readConfig, writeConfig, &setpoint},
    {Modbus::HOLDING_REGISTER, RegAddr::CONFIG_MODE, 1, readConfig, writeConfig, &mode},
    {Modbus::HOLDING_REGISTER, RegAddr::FLOAT_VALUE, 2, readFloat, writeFloat},
    {Modbus::INPUT_REGISTER, RegAddr::SENSOR_TEMP, temperature},
    {Modbus::INPUT_REGISTER, RegAddr::SENSOR_HUMIDITY, humidity},
    {Modbus::INPUT_REGISTER, RegAddr::STATS_BLOCK, 3, readStats},
    {Modbus::INPUT_REGISTER, RegAddr::TIMESTAMP, 2, readUptime},
};
static_assert(Modbus::isValidWordTable(words));
ModbusServer server(interfaceRTU, words, DEMO_SLAVE_ID);

static void simulationTask(void*) {
    while (true) {
        vTaskDelay(pdMS_TO_TICKS(2000));
        const int deltaT = int(esp_random() % 41) - 20;
        const int deltaH = int(esp_random() % 101) - 50;
        const uint16_t temp = std::clamp<int>(temperature.load() + deltaT, 150, 350);
        temperature = temp;
        humidity = std::clamp<int>(humidity.load() + deltaH, 200, 900);
        const auto pair = extrema.load();
        const auto low = std::min(uint16_t(pair >> 16), temp);
        const auto high = std::max(uint16_t(pair), temp);
        extrema = (uint32_t(low) << 16) | high;
        tempAlarm = temp > 300 || temp < 200;
        uptime = xTaskGetTickCount() / configTICK_RATE_HZ;
        ESP_LOGI(TAG_DATA, "Temp %.1f°C | Hum %.1f%%", temp / 10.0f, humidity.load() / 10.0f);
    }
}

extern "C" void app_main(void)
{
    ESP_LOGI(TAG_APP, "Starting Modbus RTU Server (ESP-IDF)");

    // ===================================================================================
    // MODBUS INIT
    // ===================================================================================

    // Initialize UART
    esp_err_t uartInitResult = uart.begin();
    if (uartInitResult != ESP_OK) {
        ESP_LOGE(TAG_APP, "UART initialization failed: %s", esp_err_to_name(uartInitResult));
        return;
    }

    // Initialize Modbus Server
    ModbusServer::Result serverInitResult = server.begin();
    if (serverInitResult != ModbusServer::SUCCESS) {
        ESP_LOGE(TAG_APP, "Modbus server initialization failed: %s", ModbusServer::toString(serverInitResult));
        return;
    }

    // ===================================================================================
    // APP LAUNCH
    // ===================================================================================

    // Launch simulation task
    xTaskCreate(simulationTask, "demoSim", 4096, nullptr, 5, nullptr);
    ESP_LOGI(TAG_APP, "Server ready on UART %d @ %lu bauds", uartCfg.uartNum, uartCfg.baud);


    // Main loop (nothing to do here)
    while (true) {
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}
