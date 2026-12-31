/**
 * @file ModbusHAL_UART.h
 * @brief Event-driven HAL wrapper for UART using ESP UART API (header)
 */

#pragma once

#include "core/ModbusCore.h"
#include "utils/ModbusDebug.hpp"
#include "driver/uart.h"
#include "driver/gpio.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"

#if defined(ARDUINO_ARCH_ESP32)
#include <HardwareSerial.h> // For Arduino compatibility
#endif

// ESP-IDF < 5 (e.g. Arduino-ESP32 2.x) has no LP-UART and no SOC_UART_HP_NUM: every port is an
// HP port. Without this, `#if SOC_UART_HP_NUM > 1` reads 0 and Serial1/Serial2 are not recognized.
#ifndef SOC_UART_HP_NUM
    #define SOC_UART_HP_NUM SOC_UART_NUM
#endif

#ifndef EZMODBUS_HAL_UART_EVT_Q_SIZE // UART event queue size (# of events)
    #define EZMODBUS_HAL_UART_EVT_Q_SIZE 20
#endif

#ifndef EZMODBUS_HAL_UART_SOFT_DE_ACTIVE_HIGH // Software DE polarity (1 = active-high, 0 = active-low)
    #define EZMODBUS_HAL_UART_SOFT_DE_ACTIVE_HIGH 1
#endif

#ifndef EZMODBUS_HAL_UART_SOFT_DE_GUARD_US // Extra delay (us) after TX before releasing software DE (0 = auto, ~2 bit-times from baud)
    #define EZMODBUS_HAL_UART_SOFT_DE_GUARD_US 0
#endif

#if (SOC_UART_LP_NUM >= 1)
// LP-UART clock source. Default (RC_FAST) works in every power mode but is imprecise (~±7%),
// which can corrupt frames against an accurate peer. For an always-awake RTU bus, override with
// LP_UART_SCLK_XTAL_D2 (crystal-derived, accurate; not available in deep sleep).
#ifndef EZMODBUS_HAL_UART_LP_SCLK
    #define EZMODBUS_HAL_UART_LP_SCLK LP_UART_SCLK_DEFAULT
#endif
#endif

namespace ModbusInterface { class RTU; }

namespace ModbusHAL {

class UART {
public:

// ===================================================================================
// CONSTANTS
// ===================================================================================

    // Internal constants for the UART driver
    static constexpr int MAX_TOUT_THRESH = 102;
    static constexpr int DRIVER_RX_BUFFER_SIZE = 512; 
    // Room for a full RTU frame plus the IDF ring's record headers and wrapping.
    // The ISR can refill even a 16-byte LP FIFO while the task is preempted.
    static constexpr int DRIVER_TX_BUFFER_SIZE = 512;
    static constexpr int DRIVER_EVENT_QUEUE_SIZE = (int)EZMODBUS_HAL_UART_EVT_Q_SIZE; // Will be used internally
    static constexpr int WRITE_TIMEOUT_MS = 1000;
    static constexpr int READ_TIMEOUT_MS = 10;

    // Accepted baud rate range (the driver may still refuse a rate its clock can't achieve)
    static constexpr uint32_t MIN_BAUD_RATE = 300;
    static constexpr uint32_t MAX_BAUD_RATE = 5000000;

    // Safety margin (symbols) on the RX frame-gap backstop for ISR/scheduler latency
    static constexpr uint32_t RX_FRAME_GAP_MARGIN_SYMBOLS = 4;

    // Soft DE (RS485 direction control by GPIO for LP-UART ports)
    static constexpr bool SOFT_DE_ACTIVE_HIGH = (bool)EZMODBUS_HAL_UART_SOFT_DE_ACTIVE_HIGH;
    static constexpr uint32_t SOFT_DE_GUARD_US = (uint32_t)EZMODBUS_HAL_UART_SOFT_DE_GUARD_US;

    // Configuration flags
    static constexpr uint32_t CONFIG_5N1 = UART_DATA_5_BITS | (UART_PARITY_DISABLE << 8) | (UART_STOP_BITS_1 << 16);
    static constexpr uint32_t CONFIG_5N2 = UART_DATA_5_BITS | (UART_PARITY_DISABLE << 8) | (UART_STOP_BITS_2 << 16);
    static constexpr uint32_t CONFIG_5E1 = UART_DATA_5_BITS | (UART_PARITY_EVEN    << 8) | (UART_STOP_BITS_1 << 16);
    static constexpr uint32_t CONFIG_5E2 = UART_DATA_5_BITS | (UART_PARITY_EVEN    << 8) | (UART_STOP_BITS_2 << 16);
    static constexpr uint32_t CONFIG_5O1 = UART_DATA_5_BITS | (UART_PARITY_ODD     << 8) | (UART_STOP_BITS_1 << 16);
    static constexpr uint32_t CONFIG_5O2 = UART_DATA_5_BITS | (UART_PARITY_ODD     << 8) | (UART_STOP_BITS_2 << 16);
    static constexpr uint32_t CONFIG_6N1 = UART_DATA_6_BITS | (UART_PARITY_DISABLE << 8) | (UART_STOP_BITS_1 << 16);
    static constexpr uint32_t CONFIG_6N2 = UART_DATA_6_BITS | (UART_PARITY_DISABLE << 8) | (UART_STOP_BITS_2 << 16);
    static constexpr uint32_t CONFIG_6E1 = UART_DATA_6_BITS | (UART_PARITY_EVEN    << 8) | (UART_STOP_BITS_1 << 16);
    static constexpr uint32_t CONFIG_6E2 = UART_DATA_6_BITS | (UART_PARITY_EVEN    << 8) | (UART_STOP_BITS_2 << 16);
    static constexpr uint32_t CONFIG_6O1 = UART_DATA_6_BITS | (UART_PARITY_ODD     << 8) | (UART_STOP_BITS_1 << 16);
    static constexpr uint32_t CONFIG_6O2 = UART_DATA_6_BITS | (UART_PARITY_ODD     << 8) | (UART_STOP_BITS_2 << 16);
    static constexpr uint32_t CONFIG_7N1 = UART_DATA_7_BITS | (UART_PARITY_DISABLE << 8) | (UART_STOP_BITS_1 << 16);
    static constexpr uint32_t CONFIG_7N2 = UART_DATA_7_BITS | (UART_PARITY_DISABLE << 8) | (UART_STOP_BITS_2 << 16);
    static constexpr uint32_t CONFIG_7E1 = UART_DATA_7_BITS | (UART_PARITY_EVEN    << 8) | (UART_STOP_BITS_1 << 16);
    static constexpr uint32_t CONFIG_7E2 = UART_DATA_7_BITS | (UART_PARITY_EVEN    << 8) | (UART_STOP_BITS_2 << 16);
    static constexpr uint32_t CONFIG_7O1 = UART_DATA_7_BITS | (UART_PARITY_ODD     << 8) | (UART_STOP_BITS_1 << 16);
    static constexpr uint32_t CONFIG_7O2 = UART_DATA_7_BITS | (UART_PARITY_ODD     << 8) | (UART_STOP_BITS_2 << 16);
    static constexpr uint32_t CONFIG_8N1 = UART_DATA_8_BITS | (UART_PARITY_DISABLE << 8) | (UART_STOP_BITS_1 << 16);
    static constexpr uint32_t CONFIG_8N2 = UART_DATA_8_BITS | (UART_PARITY_DISABLE << 8) | (UART_STOP_BITS_2 << 16);
    static constexpr uint32_t CONFIG_8E1 = UART_DATA_8_BITS | (UART_PARITY_EVEN    << 8) | (UART_STOP_BITS_1 << 16);
    static constexpr uint32_t CONFIG_8E2 = UART_DATA_8_BITS | (UART_PARITY_EVEN    << 8) | (UART_STOP_BITS_2 << 16);
    static constexpr uint32_t CONFIG_8O1 = UART_DATA_8_BITS | (UART_PARITY_ODD     << 8) | (UART_STOP_BITS_1 << 16);
    static constexpr uint32_t CONFIG_8O2 = UART_DATA_8_BITS | (UART_PARITY_ODD     << 8) | (UART_STOP_BITS_2 << 16);

// ===================================================================================
// CONFIG STRUCTS
// ===================================================================================

    #if defined(ARDUINO_ARCH_ESP32)
    struct ArduinoConfig {
        HardwareSerial& serial      = Serial0;   // Port (Serial0, Serial1, ...)
        uint32_t        baud        = 115200;
        uint32_t        config      = SERIAL_8N1; // SERIAL_xx from Arduino
        int             rxPin       = UART_PIN_NO_CHANGE;
        int             txPin       = UART_PIN_NO_CHANGE;
        int             dePin       = -1;          // -1 disables RS485 helper
    };
    #endif

    // Declare IDFConfig even in Arduino build so the user may opt-in.
    struct IDFConfig {
        uart_port_t uartNum   = UART_NUM_0;
        uint32_t    baud      = 115200;
        uint32_t    config    = CONFIG_8N1;
        int         rxPin     = UART_PIN_NO_CHANGE;
        int         txPin     = UART_PIN_NO_CHANGE;
        int         dePin     = -1;
    };

    #if defined(ARDUINO_ARCH_ESP32)
    using Config = ArduinoConfig; // Default alias for this platform
    #else
    using Config = IDFConfig;
    #endif

// ===================================================================================
// CONSTRUCTORS
// ===================================================================================

    // Vanilla constructor
    UART(uart_port_t uart_num, 
            uint32_t baud_rate, 
            uint32_t config_flags = CONFIG_8N1, 
            int pin_rx = UART_PIN_NO_CHANGE, 
            int pin_tx = UART_PIN_NO_CHANGE, 
            int pin_rts_de = -1); // Accept int, will convert to gpio_num_t internally

    explicit UART(const IDFConfig& cfg);

    #if defined(ARDUINO_ARCH_ESP32)
    // Arduino constructor
    UART(HardwareSerial& serial_dev,
         uint32_t baud_rate,
         uint32_t arduino_config, // e.g. SERIAL_8N1 from Arduino's HardwareSerial.h
         int pin_rx,
         int pin_tx,
         int pin_rts_de = -1); // Accept int, will convert to gpio_num_t internally

    explicit UART(const ArduinoConfig& cfg); 
    #endif

    ~UART();

// ===================================================================================
// PUBLIC METHODS
// ===================================================================================

    [[nodiscard]] esp_err_t begin(QueueHandle_t* out_event_queue = nullptr, int intr_alloc_flags = 0);
    [[nodiscard]] esp_err_t end();

    // Read/write methods
    [[nodiscard]] int read(uint8_t* buf_ptr, size_t max_len_to_read, TickType_t ticks_to_wait = pdMS_TO_TICKS(READ_TIMEOUT_MS));
    [[nodiscard]] size_t write(const uint8_t* buf, size_t size);
    int available() const;
    [[nodiscard]] esp_err_t flush_input();

    // UART config methods
    uint32_t getBaudrate() const { Lock guard(_driver_mutex); return _current_hw_config.baud_rate; }
    [[nodiscard]] esp_err_t setBaudrate(uint32_t baud_rate);
    uint32_t getConfig() const { Lock guard(_driver_mutex); return makeConfig(_current_hw_config.data_bits, _current_hw_config.parity, _current_hw_config.stop_bits); }
    [[nodiscard]] esp_err_t setConfig(uint32_t config_flags);
    [[nodiscard]] esp_err_t setParity(uart_parity_t parity);
    [[nodiscard]] esp_err_t setStopBits(uart_stop_bits_t stop_bits);
    [[nodiscard]] esp_err_t setDataBits(uart_word_length_t data_bits);

    // Helper to build config flags from individual parameters
    static constexpr uint32_t makeConfig(uart_word_length_t data, uart_parity_t parity, uart_stop_bits_t stop) {
        return static_cast<uint32_t>(data) | (static_cast<uint32_t>(parity) << 8) | (static_cast<uint32_t>(stop) << 16);
    }
    uart_port_t getPort() const { return _uart_num; }
    QueueHandle_t getRegisteredEventQueue() const { return _internal_event_queue_handle; } // Renommé pour clarté

    // Configure UART to support RS485 features
    [[nodiscard]] esp_err_t waitTxComplete(TickType_t timeout_ticks = pdMS_TO_TICKS(WRITE_TIMEOUT_MS)) const;
    [[nodiscard]] esp_err_t setRS485Mode(bool enable);

    // True when the DE pin is toggled by software (LP-UART)
    bool isSoftDE() const { Lock guard(_driver_mutex); return _soft_de; }

    [[nodiscard]] esp_err_t getBufferedDataLen(size_t* size) const;
    // The requested symbol count is capped for each line format and restored when it fits.
    [[nodiscard]] esp_err_t setTimeoutThreshold(uint8_t timeout_threshold);
    // Zero selects automatic RTU timing. A positive duration survives baud changes.
    [[nodiscard]] esp_err_t setTimeoutMicroseconds(uint64_t timeout_us);

    // Max time the RX driver can stay silent (no event) while a frame is still arriving,
    // from HW FIFO depth + idle-timeout window. Used by the RTU as a backstop when no HW
    // idle event fires (e.g. frame ending on a FIFO-full boundary, common on LP-UART).
    uint64_t getRxFrameGapTimeoutUs() const;

private:

// ===================================================================================
// PRIVATE MEMBERS
// ===================================================================================

    uart_port_t _uart_num;
    gpio_num_t _pin_rts_de;
    int _pin_rx;
    int _pin_tx;
    QueueHandle_t _internal_event_queue_handle = nullptr;
    bool _is_driver_installed = false;
    bool _formatValid = true;
    bool _rtuAttached = false;
    friend class ModbusInterface::RTU;
    QueueHandle_t attachRTU();
    void detachRTU();
    uint64_t rxIdleUs() const;

    uint16_t _emptyTxSpace = 0; // IDF versions account for ring overhead differently
    uart_config_t _current_hw_config{};
    int8_t _rx_timeout_threshold = -1; // Applied symbols, or -1 before first configuration
    enum class TimeoutUnit : uint8_t { Symbols, Microseconds };
    TimeoutUnit _timeoutUnit = TimeoutUnit::Symbols;
    uint32_t _timeoutTarget = 0;
    mutable Mutex _driver_mutex;

    bool _soft_de = false; // true when the DE pin is toggled by software (LP-UART); see SOFT_DE_* flags

// ===================================================================================
// PRIVATE METHODS
// ===================================================================================

    esp_err_t waitTxLocked(TickType_t budget, int64_t earliestUs = 0) const;
    esp_err_t applyRuntimeConfig(const uart_config_t& cfg);
    static bool isValidConfig(uint32_t flags);
    esp_err_t setRS485ModeUnsafe(bool enable);
    esp_err_t setupSoftDEUnsafe(); // Configure the DE pin as a GPIO output, idle in RX mode
    esp_err_t setConfigLocked(uint32_t flags);
    esp_err_t configureLineLocked(const uart_config_t& cfg);
    esp_err_t applyTimeoutLocked(const uart_config_t& cfg, uint32_t target, TimeoutUnit unit);
    static void decode_config_flags(uint32_t flags, uart_word_length_t& data_bits, uart_parity_t& parity, uart_stop_bits_t& stop_bits);

    #if defined(ARDUINO_ARCH_ESP32)
    static uint32_t convertArduinoConfig(uint32_t arduino_config); // Convert Arduino config to ESP-IDF config
    static uart_port_t serialArduinoToUartPort(const HardwareSerial* serial_ptr);
    #endif
};

} // namespace ModbusHAL
