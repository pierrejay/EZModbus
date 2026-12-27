/**
 * @file ModbusHAL_UART.cpp
 * @brief Event-driven HAL wrapper for UART using ESP UART API (implementation)
 */

#include "ModbusHAL_UART.h"
#include "ModbusUARTTiming.hpp"
#include "esp_rom_sys.h" // esp_rom_delay_us() for the software-DE turnaround guard

#if defined(ARDUINO_ARCH_ESP32)
    #include <Arduino.h> // Provides HardwareSerial and SERIAL_ defines
#endif

namespace ModbusHAL {

namespace {
// Match uart_hal_get_symb_len(), including rounding 1.5 stop bits to two.
unsigned symbolBits(const uart_config_t& cfg) {
    return 1 + 5 + unsigned(cfg.data_bits) + (cfg.parity != UART_PARITY_DISABLE)
        + (cfg.stop_bits == UART_STOP_BITS_1 ? 1 : 2);
}

#if CONFIG_IDF_TARGET_ESP32
constexpr unsigned maxTimeoutBits = 127 * 8;
#else
constexpr unsigned maxTimeoutBits = 1023;
#endif
} // namespace

// Vanilla constructor: always available
UART::UART(uart_port_t uart_num, 
                 uint32_t baud_rate, 
                 uint32_t config_flags, 
                 int pin_rx, 
                 int pin_tx, 
                 int pin_rts_de)
    : _uart_num(uart_num), 
      _pin_rts_de((pin_rts_de == -1) ? GPIO_NUM_NC : static_cast<gpio_num_t>(pin_rts_de)), 
      _pin_rx(pin_rx),
      _pin_tx(pin_tx),
      _is_driver_installed(false) {
        // Initialize _current_hw_config with the provided parameters (an invalid config fails begin() too)
        if (isValidConfig(config_flags)) {
            decode_config_flags(config_flags, _current_hw_config.data_bits, _current_hw_config.parity, _current_hw_config.stop_bits);
        } else {
            _formatValid = false;
            Modbus::Debug::LOG_MSGF("Invalid UART config 0x%X, interface will fail to begin()", (unsigned int)config_flags);
        }
        _current_hw_config.baud_rate = baud_rate;
        _current_hw_config.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
        // Use LP source clock for UART_LP ports
        // (enumerated after the HP ports in uart_port_t)
        #if (SOC_UART_LP_NUM >= 1)
        if ((int)_uart_num >= SOC_UART_HP_NUM) {
            _current_hw_config.lp_source_clk = EZMODBUS_HAL_UART_LP_SCLK;
        } else
        #endif
        {
            #if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)
                _current_hw_config.source_clk = UART_SCLK_DEFAULT;
            #else
                _current_hw_config.source_clk = UART_SCLK_APB;
            #endif
        }
        Modbus::Debug::LOG_MSGF("Constructor for port %d", _uart_num);
}

// Constructor from IDFConfig struct
UART::UART(const IDFConfig& cfg)
    : UART(cfg.uartNum,
           cfg.baud,
           cfg.config,
           cfg.rxPin,
           cfg.txPin,
           cfg.dePin) {}

#if defined(ARDUINO_ARCH_ESP32)
// Arduino constructor: only available for Arduino framework
UART::UART(HardwareSerial& serial_dev,
             uint32_t baud_rate,
             uint32_t arduino_config,
             int pin_rx,
             int pin_tx,
             int pin_rts_de) : UART(
          serialArduinoToUartPort(&serial_dev), // Determine uart_port_t from HardwareSerial*
          baud_rate,
          convertArduinoConfig(arduino_config),
          pin_rx,
          pin_tx,
          pin_rts_de) // Pass int directly, conversion handled by the delegated constructor
{
    // The actual initialization is done by the delegated constructor.
    Modbus::Debug::LOG_MSGF("Arduino constructor for UART port %d", getPort());
}

// Constructor from ArduinoConfig struct
UART::UART(const ArduinoConfig& cfg)
    : UART(cfg.serial,
           cfg.baud,
           cfg.config,
           cfg.rxPin,
           cfg.txPin,
           cfg.dePin) {}

#endif // ARDUINO_ARCH_ESP32

UART::~UART() {
    end();
}

/* @brief Initialize the UART driver
 * @param out_event_queue: The event queue to use for the driver
 * @param intr_alloc_flags: The interrupt allocation flags
 * @return ESP_OK on success, ESP_ERR_INVALID_STATE if the driver is already installed
 */
esp_err_t UART::begin(QueueHandle_t* out_event_queue, int intr_alloc_flags) {
    Lock guard(_driver_mutex);
    if (unsigned(_uart_num) >= UART_NUM_MAX || !_formatValid ||
        _current_hw_config.baud_rate < int(MIN_BAUD_RATE) ||
        _current_hw_config.baud_rate > int(MAX_BAUD_RATE)) {
        Modbus::Debug::LOG_MSGF("Port %d invalid (unrecognized Serial, out-of-range port or invalid config), cannot begin", (int)_uart_num);
        return ESP_ERR_INVALID_ARG;
    }
    // Serialize the ownership check through installation across HAL instances.
    // uart_param_config and uart_set_pin already change the live peripheral.
    static Mutex startup;
    Lock starting(startup);
    if (_is_driver_installed || uart_is_driver_installed(_uart_num)) {
        return ESP_ERR_INVALID_STATE;
    }

    // DE pin management:
    //  - HP UART -> hardware RS485 half-duplex mode
    //  - LP UART -> soft GPIO toggling (RS485 mode unavailable)
    // A failed begin() leaves the object as it was: the members change once everything succeeded
    const bool has_de = (_pin_rts_de != GPIO_NUM_NC);
    bool soft_de = false;
    #if (SOC_UART_LP_NUM >= 1)
    if (has_de && (int)_uart_num >= SOC_UART_HP_NUM) {
        soft_de = true;
    }
    #endif

    esp_err_t err = uart_param_config(_uart_num, &_current_hw_config);
    if (err != ESP_OK) {
#ifdef EZMODBUS_DEBUG
        Modbus::Debug::LOG_MSGF("Error: uart_param_config failed for port %d: %s", _uart_num, esp_err_to_name(err));
#endif
        return err;
    }

    int rts_pin_to_set = (has_de && !soft_de) ? (int)_pin_rts_de : UART_PIN_NO_CHANGE;
    err = uart_set_pin(_uart_num, _pin_tx, _pin_rx, rts_pin_to_set, UART_PIN_NO_CHANGE /*CTS*/);
    if (err != ESP_OK) {
#ifdef EZMODBUS_DEBUG
        Modbus::Debug::LOG_MSGF("Error: uart_set_pin FAILED for port %d with TX:%d RX:%d RTS:%d Error: %s", _uart_num, _pin_tx, _pin_rx, rts_pin_to_set, esp_err_to_name(err));
#endif
        return err;
    }

    err = uart_driver_install(_uart_num, DRIVER_RX_BUFFER_SIZE, DRIVER_TX_BUFFER_SIZE, 
                              DRIVER_EVENT_QUEUE_SIZE, 
                              &_internal_event_queue_handle, 
                              intr_alloc_flags);
    if (err != ESP_OK) {
#ifdef EZMODBUS_DEBUG
        Modbus::Debug::LOG_MSGF("Error: uart_driver_install failed for port %d: %s", _uart_num, esp_err_to_name(err));
#endif
        _internal_event_queue_handle = nullptr; 
        return err;
    }
    
    // From here, a failure uninstalls the driver
    auto failInstalled = [this](esp_err_t e) {
        uart_driver_delete(_uart_num);
        _internal_event_queue_handle = nullptr;
        return e;
    };

    if (!_internal_event_queue_handle && DRIVER_EVENT_QUEUE_SIZE > 0) {
         Modbus::Debug::LOG_MSGF("Error: uart_driver_install succeeded but queue handle is null for port %d", _uart_num);
         return failInstalled(ESP_FAIL);
    }

    if (has_de) {
        err = soft_de ? setupSoftDEUnsafe() : setRS485ModeUnsafe(true);
        if (err != ESP_OK) {
#ifdef EZMODBUS_DEBUG
            Modbus::Debug::LOG_MSGF("Error: Failed to set up RS485 direction control for port %d: %s", _uart_num, esp_err_to_name(err));
#endif
            return failInstalled(err);
        }
        Modbus::Debug::LOG_MSGF("Port %d configured for RS485 Half-Duplex with %s DE on pin %d", _uart_num, soft_de ? "soft" : "hw", (int)_pin_rts_de);
    }

    size_t emptySpace = 0;
    err = uart_get_tx_buffer_free_size(_uart_num, &emptySpace);
    if (err != ESP_OK) return failInstalled(err);
    _emptyTxSpace = emptySpace;
    _soft_de = soft_de;
    _is_driver_installed = true;
    if (out_event_queue) *out_event_queue = _internal_event_queue_handle;

    // Guarantee an RX idle-timeout event at the end of every frame, even one that ends exactly
    // on a FIFO-full boundary (required for LP-UART)
    uart_set_always_rx_timeout(_uart_num, true);

    Modbus::Debug::LOG_MSGF("Port %d initialized. Baud: %d, Config: 0x%X, TX:%d, RX:%d, DE:%d", _uart_num, _current_hw_config.baud_rate, (unsigned)makeConfig(_current_hw_config.data_bits, _current_hw_config.parity, _current_hw_config.stop_bits), _pin_tx, _pin_rx, (int)_pin_rts_de);
    return ESP_OK;
}

QueueHandle_t UART::attachRTU() {
    Lock guard(_driver_mutex);
    if (_rtuAttached || !_internal_event_queue_handle) return nullptr;
    _rtuAttached = true;
    return _internal_event_queue_handle;
}

void UART::detachRTU() {
    Lock guard(_driver_mutex);
    _rtuAttached = false;
}

/* @brief Deinitialize the UART driver
 */
void UART::end() {
    Lock guard(_driver_mutex);
    // Nothing to tear down if the driver was never installed (e.g. invalid config / never begun).
    // This also avoids passing the UART_NUM_MAX sentinel to the IDF on destruction.
    if (!_is_driver_installed || _rtuAttached) return;

    esp_err_t err = uart_driver_delete(_uart_num);
    if (err != ESP_OK) {
#ifdef EZMODBUS_DEBUG
        Modbus::Debug::LOG_MSGF("Error: uart_driver_delete failed for port %d: %s", _uart_num, esp_err_to_name(err));
#endif
    }
    _is_driver_installed = false;
    _soft_de = false;
    _rx_timeout_threshold = -1;
    _internal_event_queue_handle = nullptr;
    Modbus::Debug::LOG_MSGF("Port %d de-initialized.", _uart_num);
}

/* @brief Read data from the UART driver
 * @param buf_ptr: The buffer to read the data into
 * @param max_len_to_read: The maximum number of bytes to read
 * @param ticks_to_wait: The number of ticks to wait for data
 * @return The number of bytes read, or -1 if there was an error
 */
int UART::read(uint8_t* buf_ptr, size_t max_len_to_read, TickType_t ticks_to_wait) {
    Lock guard(_driver_mutex);
    if (!_is_driver_installed || !buf_ptr || max_len_to_read == 0) {
        return -1; // Error convention: -1 for invalid parameters or driver not ready
    }
    int bytes_read = uart_read_bytes(_uart_num, buf_ptr, max_len_to_read, ticks_to_wait);
    return bytes_read;
}

/* @brief Write data to the UART driver
 * @param buf: The buffer to write the data from
 * @param size: The number of bytes to write
 * @return The number of bytes written, or 0 if there was an error
 * @note Blocks until the physical transmission is complete
 */
size_t UART::write(const uint8_t* buf, size_t size) {
    Lock guard(_driver_mutex);
    if (!_is_driver_installed || !buf || size == 0) return 0;

    // Soft DE : enable transceiver
    if (_soft_de) gpio_set_level(_pin_rts_de, SOFT_DE_ACTIVE_HIGH ? 1 : 0);

    size_t result = 0;
    const int64_t startUs = esp_timer_get_time();
    int sent_by_driver = uart_write_bytes(_uart_num, (const char*)buf, size);

    if (sent_by_driver < 0) {
        Modbus::Debug::LOG_MSGF("Error: uart_write_bytes error on port %d: %d", _uart_num, sent_by_driver);
    } else {
        const auto bits = symbolBits(_current_hw_config);
        const auto baud = _current_hw_config.baud_rate;
        const auto ms = timing::drainMs(sent_by_driver, baud, bits);
        // Older IDF versions report full free space until the ISR starts.
        // Reject impossibly early idle, allowing a bit per symbol for baud
        // rounding and fractional stop bits. Hardware still decides completion.
        const auto earliestUs = startUs + int64_t(sent_by_driver) * (bits - 1) * 1000000 / baud;
        const uint64_t ticks = (uint64_t(ms) + portTICK_PERIOD_MS - 1) / portTICK_PERIOD_MS;
        const auto budget = ticks >= portMAX_DELAY ? portMAX_DELAY - 1 : TickType_t(ticks);
        const auto tx_done_err = waitTxLocked(budget, earliestUs);
        if (tx_done_err == ESP_ERR_TIMEOUT) {
            Modbus::Debug::LOG_MSGF("Warning: uart_wait_tx_done timed out on port %d after %u ms for %d bytes", _uart_num, unsigned(ms), sent_by_driver);
        } else if (tx_done_err != ESP_OK) {
#ifdef EZMODBUS_DEBUG
            Modbus::Debug::LOG_MSGF("Error: uart_wait_tx_done failed on port %d: %s", _uart_num, esp_err_to_name(tx_done_err));
#endif
        } else if ((size_t)sent_by_driver < size) {
            Modbus::Debug::LOG_MSGF("Warning: uart_write_bytes partial write on port %d. Requested %d, sent to buffer %d", _uart_num, size, sent_by_driver);
            result = (size_t)sent_by_driver; // Number of bytes actually written
        } else {
            result = (size_t)sent_by_driver; // All requested bytes accepted and physically transmitted
        }
    }

    // Soft DE : wait guard delay & disable transceiver
    if (_soft_de) {
        uint32_t guard_us = SOFT_DE_GUARD_US;
        if (guard_us == 0) guard_us = 2000000u / _current_hw_config.baud_rate; // ~2 bit-times
        if (guard_us) esp_rom_delay_us(guard_us);
        gpio_set_level(_pin_rts_de, SOFT_DE_ACTIVE_HIGH ? 0 : 1);
    }

    return result;
}

/* @brief Get the number of bytes available in the UART driver
 * @return The number of bytes available
 */
int UART::available() const {
    Lock guard(_driver_mutex, 0);
    if (!guard.isLocked()) return 0;
    if (!_is_driver_installed) return 0;
    size_t len = 0;
    uart_get_buffered_data_len(_uart_num, &len);
    return (int)len;
}

/* @brief Flush the input buffer of the UART driver
 * @return ESP_OK on success, ESP_ERR_INVALID_STATE if the driver is not installed
 */
esp_err_t UART::flush_input(){
    Lock guard(_driver_mutex);
    if (!_is_driver_installed) return ESP_ERR_INVALID_STATE;
    return uart_flush_input(_uart_num);
}

/* @brief Set the baud rate of the UART driver
 * @param baud_rate: The baud rate to set (MIN_BAUD_RATE .. MAX_BAUD_RATE)
 * @return ESP_OK on success, ESP_ERR_INVALID_ARG out of range, or the driver's error
 * @note A refused baud rate leaves the previous one in place
 */
esp_err_t UART::setBaudrate(uint32_t baud_rate) {
    if (baud_rate < MIN_BAUD_RATE || baud_rate > MAX_BAUD_RATE) return ESP_ERR_INVALID_ARG;
    Lock guard(_driver_mutex);
    uart_config_t cfg = _current_hw_config;
    cfg.baud_rate = baud_rate;

    return applyRuntimeConfig(cfg);
}

esp_err_t UART::setConfig(uint32_t flags) {
    Lock guard(_driver_mutex);
    return setConfigLocked(flags);
}

esp_err_t UART::setConfigLocked(uint32_t flags) {
    if (!isValidConfig(flags)) return ESP_ERR_INVALID_ARG;
    auto cfg = _current_hw_config;
    decode_config_flags(flags, cfg.data_bits, cfg.parity, cfg.stop_bits);
    const auto result = applyRuntimeConfig(cfg);
    if (result == ESP_OK) _formatValid = true;
    return result;
}

esp_err_t UART::setParity(uart_parity_t parity) {
    Lock guard(_driver_mutex);
    return setConfigLocked(makeConfig(_current_hw_config.data_bits, parity, _current_hw_config.stop_bits));
}

esp_err_t UART::setStopBits(uart_stop_bits_t stop_bits) {
    Lock guard(_driver_mutex);
    return setConfigLocked(makeConfig(_current_hw_config.data_bits, _current_hw_config.parity, stop_bits));
}

esp_err_t UART::setDataBits(uart_word_length_t data_bits) {
    Lock guard(_driver_mutex);
    return setConfigLocked(makeConfig(data_bits, _current_hw_config.parity, _current_hw_config.stop_bits));
}

/* @brief Wait for the physical transmission to complete
 * @param timeout_ticks: The number of ticks to wait for the transmission to complete
 * @return ESP_OK on success, ESP_ERR_INVALID_STATE if the driver is not installed
 */
esp_err_t UART::waitTxComplete(TickType_t timeout_ticks) const {
    Lock guard(_driver_mutex);
    if (!_is_driver_installed) return ESP_ERR_INVALID_STATE;
    return waitTxLocked(timeout_ticks);
}

// On a second core the first idle check may race the ISR feeding the FIFO.
// Observe an empty software ring *before* trusting hardware idle. Normally the
// first wait sleeps through TX and the second simply confirms the last bit.
esp_err_t UART::waitTxLocked(TickType_t budget, int64_t earliestUs) const {
    const auto start = xTaskGetTickCount();
    TickType_t remaining = budget;
    for (;;) {
        size_t space = 0;
        auto err = uart_get_tx_buffer_free_size(_uart_num, &space);
        if (err != ESP_OK) return err;
        const bool drained = space == _emptyTxSpace && esp_timer_get_time() >= earliestUs;
        err = uart_wait_tx_done(_uart_num, remaining);
        if (err != ESP_OK || drained) return err;
        const TickType_t elapsed = xTaskGetTickCount() - start;
        if (elapsed >= budget) return ESP_ERR_TIMEOUT;
        remaining = budget - elapsed;
    }
}

/* @brief Set the RS485 mode of the UART driver
 * @param enable: True to enable RS485 mode, false to disable
 * @return ESP_OK on success, ESP_ERR_INVALID_STATE if the driver is not installed
 * @note If the DE/RTS pin is not available, the driver will fall back to UART mode
 * @note This function should only be called after the IDF driver has been installed
 */
esp_err_t UART::setRS485Mode(bool enable) {
    Lock guard(_driver_mutex);
    if (!_is_driver_installed) return ESP_ERR_INVALID_STATE;
#if SOC_UART_LP_NUM >= 1
    if (int(_uart_num) >= SOC_UART_HP_NUM) {
        if (enable && _pin_rts_de == GPIO_NUM_NC) return ESP_ERR_INVALID_ARG;
        // The GPIO was configured at begin() and write() leaves it in RX mode.
        _soft_de = enable;
        return ESP_OK;
    }
#endif
    return setRS485ModeUnsafe(enable);
}

/* @brief Get the number of bytes available in the UART driver
 * @param size: The number of bytes available
 * @return ESP_OK on success, ESP_ERR_INVALID_STATE if the driver is not installed
 */
esp_err_t UART::getBufferedDataLen(size_t* size) const {
    Lock guard(_driver_mutex, 0);
    if (!guard.isLocked()) return ESP_ERR_TIMEOUT;
    if (!_is_driver_installed || !size) return ESP_ERR_INVALID_STATE;
    return uart_get_buffered_data_len(_uart_num, size);
}

/* @brief Set the timeout threshold for the UART driver
 * @param timeout_threshold: The timeout threshold to set
 * @return ESP_OK on success, ESP_ERR_INVALID_STATE if the driver is not installed
 */
esp_err_t UART::setTimeoutThreshold(uint8_t timeout_threshold) {
    Lock guard(_driver_mutex);
    if (!_is_driver_installed) return ESP_ERR_INVALID_STATE;
    return applyTimeoutLocked(_current_hw_config, timeout_threshold, TimeoutUnit::Symbols);
}

/* @brief Enable RS485 mode on UART driver
 * @return ESP_OK on success, ESP_ERR_INVALID_ARG on parameter error
 * @note _driver_mutex must be held to call this function!
 */
esp_err_t UART::setRS485ModeUnsafe(bool enable) {
    if (_pin_rts_de == GPIO_NUM_NC && enable) {
        return ESP_ERR_INVALID_ARG; // Impossible to enable RS485 mode without DE/RTS pin
    }
    uart_mode_t mode = enable ? UART_MODE_RS485_HALF_DUPLEX : UART_MODE_UART;
    return uart_set_mode(_uart_num, mode);
}

/* @brief Configure the DE/RTS pin as a GPIO output for software direction control
 * @return ESP_OK on success
 * @note Used on LP-UART ports, which the ESP-IDF cannot drive in hardware RS485 mode.
 *       The pin is left idle in receive mode (DE de-asserted); write() toggles it around TX.
 * @note _driver_mutex must be held to call this function!
 */
esp_err_t UART::setupSoftDEUnsafe() {
    if (_pin_rts_de == GPIO_NUM_NC) return ESP_ERR_INVALID_ARG;
    gpio_config_t io = {};
    io.pin_bit_mask  = 1ULL << (uint32_t)_pin_rts_de;
    io.mode          = GPIO_MODE_OUTPUT;
    io.pull_up_en    = GPIO_PULLUP_DISABLE;
    io.pull_down_en  = GPIO_PULLDOWN_DISABLE;
    io.intr_type     = GPIO_INTR_DISABLE;
    esp_err_t err = gpio_config(&io);
    if (err != ESP_OK) return err;
    // Idle in receive mode: DE de-asserted (opposite of the active level)
    return gpio_set_level(_pin_rts_de, SOFT_DE_ACTIVE_HIGH ? 0 : 1);
}

esp_err_t UART::setTimeoutMicroseconds(uint64_t us) {
    Lock guard(_driver_mutex);
    if (!_is_driver_installed) return ESP_ERR_INVALID_STATE;
    const auto target = uint32_t(us > UINT32_MAX ? UINT32_MAX : us);
    return applyTimeoutLocked(_current_hw_config, target, TimeoutUnit::Microseconds);
}

esp_err_t UART::applyTimeoutLocked(const uart_config_t& cfg, uint32_t target, TimeoutUnit unit) {
    const auto bits = symbolBits(cfg);
    const auto symbols = unit == TimeoutUnit::Symbols
        ? std::min<unsigned>(target, maxTimeoutBits / bits)
        : timing::rxSymbols(target ? target : timing::silenceUs(cfg.baud_rate), cfg.baud_rate, bits, maxTimeoutBits);
    const uint8_t applied = std::min<unsigned>(symbols, MAX_TOUT_THRESH - 1);
    const auto err = uart_set_rx_timeout(_uart_num, applied);
    if (err == ESP_OK) {
        _rx_timeout_threshold = applied;
        _timeoutTarget = target;
        _timeoutUnit = unit;
    }
    return err;
}

// Silence already counted by the UART when it reports an RX timeout.
uint64_t UART::rxIdleUs() const {
    Lock guard(_driver_mutex);
    if (_rx_timeout_threshold <= 0) return 0;
    return uint64_t(_rx_timeout_threshold) * symbolBits(_current_hw_config) * 1000000
        / _current_hw_config.baud_rate;
}

uint64_t UART::getRxFrameGapTimeoutUs() const {
    Lock guard(_driver_mutex);
    if (!_is_driver_installed) return 0;
    uint32_t fifoLen =
    #if (SOC_UART_LP_NUM >= 1)
        ((int)_uart_num >= SOC_UART_HP_NUM) ? (uint32_t)SOC_LP_UART_FIFO_LEN :
    #endif
        (uint32_t)SOC_UART_FIFO_LEN;
    const auto symbols = fifoLen + std::max<int>(0, _rx_timeout_threshold) + RX_FRAME_GAP_MARGIN_SYMBOLS;
    const auto baud = _current_hw_config.baud_rate;
    return (uint64_t(symbols) * symbolBits(_current_hw_config) * 1000000 + baud - 1) / baud;
}

// All setters and write() share the same lock. Never switch settings during TX.
esp_err_t UART::applyRuntimeConfig(const uart_config_t& cfg) {
    if (_is_driver_installed) {
        const auto drained = waitTxLocked(pdMS_TO_TICKS(WRITE_TIMEOUT_MS));
        if (drained != ESP_OK) return drained;
        const auto err = configureLineLocked(cfg);
        if (err != ESP_OK) {
            if (configureLineLocked(_current_hw_config) != ESP_OK) {
                Modbus::Debug::LOG_MSG("UART rollback failed, reinitialize the link");
                return ESP_ERR_INVALID_STATE;
            }
            return err;
        }
    }
    _current_hw_config = cfg;
    return ESP_OK;
}

esp_err_t UART::configureLineLocked(const uart_config_t& cfg) {
    // Targeted setters preserve the current UART/RS485 mode.
    esp_err_t err = uart_set_baudrate(_uart_num, cfg.baud_rate);
    if (err == ESP_OK) err = uart_set_word_length(_uart_num, cfg.data_bits);
    if (err == ESP_OK) err = uart_set_parity(_uart_num, cfg.parity);
    if (err == ESP_OK) err = uart_set_stop_bits(_uart_num, cfg.stop_bits);
    if (err != ESP_OK || _rx_timeout_threshold < 0) return err;
    return applyTimeoutLocked(cfg, _timeoutTarget, _timeoutUnit);
}

/* @brief Check packed config flags against the IDF values
 * @param flags: Packed config flags (see CONFIG_xxx constants)
 * @return true if data bits, parity & stop bits are all valid
 */
bool UART::isValidConfig(uint32_t flags) {
    // Checked as integers: an out of range value can't be converted to the IDF enums
    const uint32_t dataBits = flags & 0xFF;
    const uint32_t parity = (flags >> 8) & 0xFF;
    const uint32_t stopBits = (flags >> 16) & 0xFF;
    return (flags >> 24) == 0 && dataBits <= (uint32_t)UART_DATA_8_BITS &&
           (parity == (uint32_t)UART_PARITY_DISABLE || parity == (uint32_t)UART_PARITY_EVEN || parity == (uint32_t)UART_PARITY_ODD) &&
           stopBits >= (uint32_t)UART_STOP_BITS_1 && stopBits <= (uint32_t)UART_STOP_BITS_2;
}

/* @brief Decode the config flags into data bits, parity, and stop bits 
 * @param flags: The config flags
 * @param data_bits: The data bits
 * @param parity: The parity
 * @param stop_bits: The stop bits
 */
void UART::decode_config_flags(uint32_t flags, uart_word_length_t& data_bits, uart_parity_t& parity, uart_stop_bits_t& stop_bits) {
    data_bits = (uart_word_length_t)(flags & 0xFF);
    parity = (uart_parity_t)((flags >> 8) & 0xFF);
    stop_bits = (uart_stop_bits_t)((flags >> 16) & 0xFF);
}


#if defined(ARDUINO_ARCH_ESP32)
/* @brief Convert Arduino config to ESP-IDF config
 * @param arduino_config: The Arduino config (SerialConfig type: e.g. SERIAL_8N1)
 * @return The "Vanilla" config (see CONFIG_xxx constants)
 */
uint32_t UART::convertArduinoConfig(uint32_t arduino_config) {
    switch (arduino_config) {
        // 8-bit data
        case SERIAL_8N1: return CONFIG_8N1;
        case SERIAL_8N2: return CONFIG_8N2;
        case SERIAL_8E1: return CONFIG_8E1;
        case SERIAL_8E2: return CONFIG_8E2;
        case SERIAL_8O1: return CONFIG_8O1;
        case SERIAL_8O2: return CONFIG_8O2;
        // 7-bit data
        case SERIAL_7N1: return CONFIG_7N1;
        case SERIAL_7N2: return CONFIG_7N2;
        case SERIAL_7E1: return CONFIG_7E1;
        case SERIAL_7E2: return CONFIG_7E2;
        case SERIAL_7O1: return CONFIG_7O1;
        case SERIAL_7O2: return CONFIG_7O2;
        // 6-bit data
        case SERIAL_6N1: return CONFIG_6N1;
        case SERIAL_6N2: return CONFIG_6N2;
        case SERIAL_6E1: return CONFIG_6E1;
        case SERIAL_6E2: return CONFIG_6E2;
        case SERIAL_6O1: return CONFIG_6O1;
        case SERIAL_6O2: return CONFIG_6O2;
        // 5-bit data
        case SERIAL_5N1: return CONFIG_5N1;
        case SERIAL_5N2: return CONFIG_5N2;
        case SERIAL_5E1: return CONFIG_5E1;
        case SERIAL_5E2: return CONFIG_5E2;
        case SERIAL_5O1: return CONFIG_5O1;
        case SERIAL_5O2: return CONFIG_5O2;
        default:
            Modbus::Debug::LOG_MSGF("Unknown Arduino UART config: 0x%X", arduino_config);
            return UINT32_MAX; // Delegating constructor rejects invalid packed settings.
    }
}

/* @brief Map a HardwareSerial instance to its corresponding uart_port_t
 * @param serial_ptr: pointer to the HardwareSerial (Serial0, Serial1, Serial2)
 * @return uart_port_t corresponding to the hardware instance, or UART_NUM_MAX if the
 *         instance is not one of the global Serial0/1/2 objects (begin() will then fail)
 * @note Only the global Serial0/1/2 objects are supported. For a manually-created
 *       HardwareSerial, use the constructor taking an explicit uart_port_t instead.
 */
uart_port_t UART::serialArduinoToUartPort(const HardwareSerial* serial_ptr) {
    // Serial0 always exists and is a HardwareSerial instance.
    if (serial_ptr == &Serial0) return UART_NUM_0;
    // Guard on SOC_UART_HP_NUM, not SOC_UART_NUM: the latter also counts the LP-UART, but
    // Serial1/Serial2 and UART_NUM_1/2 only exist for HP ports (e.g. on ESP32-C6 SOC_UART_NUM
    // is 3 while SOC_UART_HP_NUM is 2, so UART_NUM_2 is undefined).
    #if SOC_UART_HP_NUM > 1
        if (serial_ptr == &Serial1) return UART_NUM_1;
    #endif
    #if SOC_UART_HP_NUM > 2
        if (serial_ptr == &Serial2) return UART_NUM_2;
    #endif
    // begin() rejects this sentinel even after a valid setConfig().
    Modbus::Debug::LOG_MSG("Could not identify Serial UART port (use Serial0/1/2 or the explicit-port constructor)");
    return UART_NUM_MAX;
}

#endif // ARDUINO_ARCH_ESP32

} // namespace ModbusHAL
