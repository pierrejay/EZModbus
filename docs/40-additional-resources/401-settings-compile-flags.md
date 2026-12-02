# Settings (compile flags)

The following settings are editable via compile flags. Default settings are recommended for stability, use with caution.

## Usage

### PlatformIO (ESP32 Arduino)

In your `platformio.ini`, add compile flags to the `build_flags` section:

```ini
[env:esp32dev]
platform = espressif32
board = esp32dev
framework = arduino

build_flags =
    -DEZMODBUS_DEBUG                            ; Enable debug output
    -DEZMODBUS_CLIENT_REQ_TIMEOUT=2000          ; Custom client timeout (2s)
    -DEZMODBUS_TCP_TXN_SAFETY_TIMEOUT=10000     ; Custom TCP safety timeout (10s)
    -DEZMODBUS_SERVER_MAX_INTERFACES=4          ; Allow up to 4 interfaces per server
    -DEZMODBUS_SERVER_REQ_MUTEX_TIMEOUT_MS=100  ; 100ms mutex timeout
    ...                                         ; Other flags
```

### ESP-IDF (CMake)

Add compile definitions in your **project root's** `CMakeLists.txt`:

```cmake
# The following lines of boilerplate have to be in your project's
# CMakeLists in this exact order for cmake to work correctly
cmake_minimum_required(VERSION 3.16)

# -> Add this section HERE (not after include/project)
add_compile_definitions(
    EZMODBUS_DEBUG                            # Enable debug output
    EZMODBUS_CLIENT_REQ_TIMEOUT=2000          # Custom client timeout (2s)
    EZMODBUS_SERVER_MAX_INTERFACES=4          # Allow up to 4 interfaces per server
    EZMODBUS_SERVER_REQ_MUTEX_TIMEOUT_MS=100  # 100ms mutex timeout
    ...                                       # Other flags
)

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(hello_world)
```

For now, EZModbus doesn't provide config items editable directly via IDF's `menuconfig`.

## Settings per file

### ModbusServer.h

* **`EZMODBUS_SERVER_MAX_WORD_SIZE`**
    * Max Word size (# Modbus registers per Word)
    * Default: 8

* **`EZMODBUS_SERVER_MAX_INTERFACES`**
    * Maximum number of interfaces supported by multi-interface servers
    * Default: 2

* **`EZMODBUS_SERVER_REQ_MUTEX_TIMEOUT_MS`**
    * Default timeout for request mutex in multi-interface servers (ms)
    * Default: UINT32_MAX (blocking mode)

### ModbusClient.h

* **`EZMODBUS_CLIENT_REQ_TIMEOUT`**
    * Timeout before aborting a request if no response received from server (ms)
    * Default: 1000

### ModbusBridge.hpp

* **`EZMODBUS_BRIDGE_TIMEOUT_MS`**
    * Timeout before the bridge replies a `GATEWAY_TARGET_DEVICE_FAILED_TO_RESPOND` exception if the device behind it doesn't answer (ms)
    * Can also be set per bridge in its constructor
    * Must be below `EZMODBUS_TCP_TXN_SAFETY_TIMEOUT`
    * Default: 1000
* **`EZMODBUS_BRIDGE_QUEUE_SIZE`**
    * Requests waiting their turn while the bridge forwards one (#); beyond, `SLAVE_DEVICE_BUSY`
    * Each one takes a frame (~270 bytes) in the bridge
    * Default: 4

### ModbusRTU.h

* **`EZMODBUS_RTU_TASK_STACK_SIZE`**
    * Stack size of RTU task (bytes)
    * Default: 4096

### ModbusTCP.h

* **`EZMODBUS_TCP_TXN_SAFETY_TIMEOUT`**
    * Timeout before closing a transaction after 1st message if no response from server or client (ms)
    * Default: 5000
* **`EZMODBUS_TCP_RXTX_TASK_STACK_SIZE`**
    * Stack size of TCP task (bytes)
    * Default: 4096, or 6144 if debug enabled

### ModbusHAL_UART.h

* **`EZMODBUS_HAL_UART_EVT_Q_SIZE`**
    * Size of IDF UART event queue (# events)
    * Default: 20

* **`EZMODBUS_HAL_UART_SOFT_DE_ACTIVE_HIGH`**
    * Polarity of the software DE pin used on LP-UART ports (1 = active-high, 0 = active-low)
    * Only used for Soft DE mode (LP-UART)
    * Default: 1 (active-high)

* **`EZMODBUS_HAL_UART_SOFT_DE_GUARD_US`**
    * Extra delay (µs) after a transmission before releasing the software DE pin
    * Only used for Soft DE mode (LP-UART)
    * Default: 0 (auto: ~2 bit-times computed from the baud rate)

* **`EZMODBUS_HAL_UART_LP_SCLK`**
    * Clock source for LP-UART ports (targets with an LP-UART only)
    * `LP_UART_SCLK_DEFAULT` (RC_FAST): tested up to 115200 baud but imprecise (~±7%)
    * `LP_UART_SCLK_XTAL_D2`: crystal-derived, more accurate
    * Default: `LP_UART_SCLK_DEFAULT`

### ModbusHAL_TCP.h

* **`EZMODBUS_HAL_TCP_MAX_ACTIVE_SOCKETS`**
    * Maximum number of simultaneously tracked TCP sockets
    * Default: 4
* **`EZMODBUS_HAL_TCP_RX_Q_SIZE`**
    * Size of TCP driver RX queue size (# frames)
    * Default: 16
* **`EZMODBUS_HAL_TCP_TASK_STACK_SIZE`**
    * Stack size of TCP driver task (bytes)
    * Default: 4096
* **`EZMODBUS_HAL_TCP_KEEPALIVE_IDLE_S`**
    * TCP keepalive: idle time before the first probe (s), 0 disables keepalive
    * A dead peer (powered off, cable cut) is detected after `IDLE + INTVL × CNT` seconds without traffic, and its connection is closed
    * Default: 10
* **`EZMODBUS_HAL_TCP_KEEPALIVE_INTVL_S`**
    * TCP keepalive: interval between probes (s)
    * Default: 5
* **`EZMODBUS_HAL_TCP_KEEPALIVE_CNT`**
    * TCP keepalive: unanswered probes before the connection is closed (#)
    * Default: 3
* **`EZMODBUS_HAL_TCP_EVICT_IDLE_S`**
    * TCP server with all its sockets taken: a new connection replaces the one that hasn't sent anything for the longest time, if for at least this time (s). 0 refuses the new connection
    * A client that leaks connections (reconnects without closing the old ones) can't lock the server out. A connection is never closed while there is room
    * Keep it above the longest response time (Bridge: (queue size + 1) × downstream timeout)
    * Default: 30

### ModbusDebug.hpp

* **`EZMODBUS_DEBUG`**
    * Enables Debug logs
    * Default: undefined = no logs (no value, just a flag)
    * ESP-IDF: also set `CONFIG_FREERTOS_TIMER_TASK_STACK_DEPTH=4096` (see [Logging/debugging](404-logging-debugging.md))
* **`EZMODBUS_MAX_DEBUG_MSG_SIZE`**
    * Max length of debug message including null terminator (char)
    * Default: 256 (minimum: 32)

### ModbusLogger.hpp

* **`EZMODBUS_LOG_Q_SIZE`**
    * Log message queue size (# messages)
    * Default: 16
* **`EZMODBUS_LOG_MAX_MSG_SIZE`**
    * Maximum length for a formatted message (char)
    * Default: 256 (minimum: 16)
* **`EZMODBUS_LOG_TASK_PRIORITY`**
    * Priority of Log task
    * Default: 1
* **`EZMODBUS_LOG_TASK_STACK_SIZE`**
    * Stack size of Log task (bytes)
    * Default: 4096
* **`EZMODBUS_LOG_TASK_CORE`**
    * Log task core affinity
    * Default: 0 on single-core targets, 1 otherwise
* **`EZMODBUS_LOG_OUTPUT`**
    * Log output pipe (Arduino only)
    * Default: `Serial` on Arduino. On ESP-IDF logs go to the IDF console (stdout) configured in menuconfig.
* **`EZMODBUS_LOG_CHUNK_SIZE`**
    * Log output chunk size for Arduino streams
    * Default: 64 on Arduino, unused on ESP-IDF
* **`EZMODBUS_LOG_FLUSH`**
    * Flush operation used by the log output sink
    * Default: `EZMODBUS_LOG_OUTPUT.flush()` on Arduino, `fflush(stdout)` otherwise
