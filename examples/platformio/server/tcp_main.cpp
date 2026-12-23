/**
 * @file tcp_main.cpp
 * @brief EZModbus TCP Server with a fixed Word table
 */

#include <Arduino.h>
#include <WiFi.h>
#include "EZModbus.h"

// Wi-Fi configuration
#define WIFI_SSID "My-WiFi-Network"   // Your SSID here
#define WIFI_PASS "mypassword1234"    // Your password here
#define MODBUS_PORT 502                // Standard Modbus TCP port

namespace RegAddr {
    constexpr uint16_t SENSOR_TEMP = 100;
    constexpr uint16_t SENSOR_HUMIDITY = 101;
    constexpr uint16_t CONFIG_SETPOINT = 200;
    constexpr uint16_t CONFIG_MODE = 201;
    constexpr uint16_t STATS_BLOCK = 300;
    constexpr uint16_t FLOAT_VALUE = 310;
    constexpr uint16_t TIMESTAMP = 320;
    constexpr uint16_t STATUS_FLAGS = 400;
    constexpr uint16_t ALARM_FLAGS = 500;
}

// Aliases for convenience
using TCP = ModbusHAL::TCP;
using ModbusTCP = ModbusInterface::TCP;
using ModbusServer = Modbus::Server;

// TCP server instance
TCP tcpServer(MODBUS_PORT);

// Modbus TCP interface
ModbusTCP interface(tcpServer, Modbus::SERVER);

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
ModbusServer server(interface, words);

void setup() {
    // Initialize serial for debug output
    Serial.begin(115200);
    Serial.println("\nEZModbus TCP Server - Fixed Register Map");

    // Connect to Wi-Fi network
    WiFi.mode(WIFI_STA);
    WiFi.begin(WIFI_SSID, WIFI_PASS);
    Serial.print("Connecting to WiFi");
    while (WiFi.status() != WL_CONNECTED) {
        delay(500);
        Serial.print(".");
    }
    Serial.println();
    Serial.print("Connected to WiFi, IP address: ");
    Serial.println(WiFi.localIP());

    // Start TCP server driver
    if (!tcpServer.begin()) { Serial.println("TCP init failed"); while (true) delay(1000); }
    Serial.println("TCP Server started");

    // Initialize Modbus Server
    if (server.begin() != ModbusServer::SUCCESS) {
        Serial.println("Failed to initialize Modbus Server");
        while (1) { delay(1000); } // Halt
    }

    Serial.println("Modbus server initialized");
}

void loop() {
    delay(2000);
    const int deltaT = random(-20, 21);
    const int deltaH = random(-50, 51);
    const uint16_t temp = std::clamp<int>(temperature.load() + deltaT, 150, 350);
    temperature = temp;
    humidity = std::clamp<int>(humidity.load() + deltaH, 200, 900);
    const auto pair = extrema.load();
    const auto low = std::min(uint16_t(pair >> 16), temp);
    const auto high = std::max(uint16_t(pair), temp);
    extrema = (uint32_t(low) << 16) | high;
    tempAlarm = temp > 300 || temp < 200;
    uptime = millis() / 1000;
    Serial.printf("Temperature %.1f C, humidity %.1f%%, alarm %d\n",
                  temp / 10.0f, humidity.load() / 10.0f, int(tempAlarm.load()));
}
