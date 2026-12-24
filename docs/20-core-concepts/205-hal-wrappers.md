# HAL wrappers

EZModbus introduces HAL (Hardware Abstraction Layer) wrappers that act as UART & TCP drivers separating physical peripheral management from Modbus protocol logic. This design provides framework independence, event-driven responsiveness, and user control over hardware interfaces.

The EZModbus drivers replace manual peripheral initialization such as `Serial.begin()` or `uart_driver_install()` and are then passed to the Interface objects in order to setup the Modbus link when instanciating EZModbus objects.

This separation ensures you maintain control over hardware while benefiting from optimized, event-driven peripheral management designed specifically for Modbus communication requirements.

!!! note
    The drivers must be properly initialized with `begin()` **before** the other Modbus components! Otherwise you will get an `ERR_INIT_FAILED` error when trying to initialize the Modbus application layer.

## Design philosophy

**Framework independence**

* Works natively with ESP-IDF without Arduino dependencies
* Full backward compatibility with Arduino Serial objects (UART)
* Extensible architecture for future platform support

**Event-driven**

* Zero-polling approach using FreeRTOS primitives
* Asynchronous timeout management and frame detection
* Maximum responsiveness with minimal CPU overhead when idle

**User control**

* Complete control over physical interfaces
* No hidden peripheral initialization
* Transparent configuration and error handling

## ModbusHAL::UART - UART/RS485 driver

### Features

* Encapsulates UART driver configuration and RS485 direction control
* Compatible with both Arduino `HardwareSerial` objects and native ESP-IDF
* Automatic 3.5T silence detection and DE/RE timing with built-in ESP UART API

### **Usage pattern**

The UART driver allows initialization with a `Config` struct to keep your code tidy. There are two versions of this struct :

* `IDFConfig`: always available, aliased to `Config` for ESP-IDF builds
* `ArduinoConfig`: available only on Arduino, aliased to `Config` on Arduino builds

Arduino builds can still use the IDF-style config struct, but they need to explicitly declare it as an `IDFConfig` .

#### Legacy usage: UART/RS485 - Traditional approach (Arduino style)

This example is here just to illustrate how Serial UART initialization is generally done in Arduino projects. The following sections show how it's done with EZModbus.

```cpp
// Serial parameters
uint32_t RS485_BAUD_RATE = 9600;
uint32_t RS485_CONFIG = SERIAL_8N1;
uint8_t RS485_RX_PIN = 16;
uint8_t RS485_TX_PIN = 17;
uint8_t RS485_DE_PIN = 2;

// Serial configuration
Serial2.begin(RS485_BAUD_RATE, RS485_CONFIG, RS485_RX_PIN, RS485_TX_PIN);

// Additional RE/DE pin configuration
pinMode(RS485_DE_PIN, OUTPUT);
```

#### UART/RS485 - EZModbus approach (Arduino API)

```cpp
// Raw constructor
ModbusHAL::UART UART(HardwareSerial& serial, uint32_t baudRate, uint32_t config, 
                     int rxPin, int txPin, int dePin);

// Recommended: use UART configuration structure
ModbusHAL::UART::Config uartConfig = {
    .serial = Serial1,        // SerialX instance
    .baud = 9600,             // Baud rate (bps)
    .config = SERIAL_8N1,     // Serial config: data bits, parity, stop bits
    .rxPin = 7,               // RX pin        
    .txPin = 8,               // TX pin
    .dePin = -1               // RE/DE pin (optional, -1 = disabled)
};

ModbusHAL::UART uart(uartConfig); // Create UART instance
uart.begin(); // Handles all UART and RS-485 configuration (returns an esp_err_t)
```

#### UART/RS485 - EZModbus approach (ESP-IDF API)

```cpp
// Raw constructor
ModbusHAL::UART UART(uart_port_t uartNum, uint32_t baudRate, uint32_t config, 
                     int rxPin, int txPin, int dePin);

// Recommended: use UART configuration structure
ModbusHAL::UART::Config uartConfig = {
    .uartNum = UART_NUM_2,                  // UART port num
    .baud = 9600,                           // Baud rate (bps)
    .config = ModbusHAL::UART::CONFIG_8N1,  // Serial config: data bits, parity, stop bits
    .rxPin = GPIO_NUM_7,                    // RX pin        
    .txPin = GPIO_NUM_8,                    // TX pin
    .dePin = -1                             // RE/DE pin (optional, -1 = disabled)
};

ModbusHAL::UART uart(uartConfig); // Create UART instance
uart.begin(); // Handles all UART and RS-485 configuration (returns an esp_err_t)
```

!!! warning "LP-UART limitations (ESP32-C6 / C5 / P4)"
    On chips that expose a low-power UART (`LP_UART_NUM_0`), the LP peripheral is more
    constrained than a regular HP UART. EZModbus configures its clock source automatically,
    but be aware of the following hardware/SDK limits:

    * **No hardware RS485 direction control.** The ESP-IDF only allows the LP-UART in plain
      UART mode, so the peripheral cannot toggle a DE/RTS pin automatically. When `dePin` is set
      on an LP-UART, EZModbus falls back to **software DE**: it drives the pin as a GPIO around
      each transmission (asserted before TX, released once the last stop bit is out). The pin is
      active-high by default; set `EZMODBUS_HAL_UART_SOFT_DE_ACTIVE_HIGH=0` for an active-low
      transceiver, and `EZMODBUS_HAL_UART_SOFT_DE_GUARD_US` to tune the turnaround delay (default:
      2 bit-time periods calculated at the current baudrate).
    * **Limited baud range.** The LP-UART clock divider cannot reach low baud rates: 1200
      and 2400 bps are unachievable (`begin()` returns an error from the IDF). Those speeds
      are unusual for Modbus devices anyway.
    * **Clock accuracy.** The default LP clock source (RC_FAST) is auto-calibrated at boot and
      has been validated in loopback at 9600 and 115200 bps (with and without software DE). For a
      long or timing-critical external bus, set `EZMODBUS_HAL_UART_LP_SCLK=LP_UART_SCLK_XTAL_D2`
      to derive the LP-UART clock from the crystal (more accurate, but unavailable in deep sleep).

The HAL RTU object is then passed to the Modbus interface:

```
ModbusInterface::RTU rtu(uart, Modbus::CLIENT);
```

!!! note
    * The HAL must outlive the interface using it: destroy the interface first, then the HAL.
    * The interface destructor waits for its task to finish, e.g. a frame being transmitted (up to ~300 ms at 9600 baud).
    * Never destroy the interface from a Modbus callback: the callback runs in the task it is waiting for.

The Arduino constructor takes `SERIAL_*` constants. The ESP-IDF constructor and `setConfig()` on both frameworks take `ModbusHAL::UART::CONFIG_*` constants. An unknown format or a baud rate outside 300–5000000 makes `begin()` return `ESP_ERR_INVALID_ARG`. The hardware may impose tighter limits.

#### Runtime reconfiguration

Set the baud rate and line format before `begin()` or between transactions on a running link. You can change the entire format or individual fields.

```cpp
// Change everything at once using a CONFIG_xxx constant
uart.setConfig(ModbusHAL::UART::CONFIG_8E1);

// Or change individual parameters
uart.setBaudrate(19200);
uart.setParity(UART_PARITY_EVEN);
uart.setStopBits(UART_STOP_BITS_2);
uart.setDataBits(UART_DATA_7_BITS);

// Or build a custom config from individual values
uart.setConfig(ModbusHAL::UART::makeConfig(UART_DATA_8_BITS, UART_PARITY_ODD, UART_STOP_BITS_1));
```

Before `begin()`, setters update the startup configuration. On a running port they wait for TX to drain and apply individual UART settings. Check the returned `esp_err_t` after every call. A TX timeout leaves the settings unchanged. If a driver operation fails, the HAL attempts to restore the previous line settings. An `ESP_ERR_INVALID_STATE` during reconfiguration requires reinitializing the link before resuming.

ESP-IDF buffers outgoing bytes in a 512-byte TX ring. The UART interrupt can refill the hardware FIFO even when another task runs. Before reporting success, the HAL checks that the ring has drained and the hardware has finished transmitting. This keeps the RTU silence interval and software DE release tied to the end of transmission.

The RTU interface tracks the baud rate automatically. Up to 19200 baud it uses 3.5 character times at 11 bits per character, rounded up to microseconds. Above that it uses 1750 µs. A manual `setSilenceTimeMs()` override survives baud changes. Use `setSilenceTimeBaud()` to restore automatic timing. The RX threshold is expressed in symbols of the configured format and limited by hardware. Long requested gaps may exceed that RX limit. The minimum TX silence is preserved.

!!! warning
    Pause traffic on all peers before changing line settings or RTU silence. Each setter locks independently. A Client wait timeout can leave a transaction running on the bus.

**Changing the baud rate through a Server register**

Store the requested rate in the write handler and let the Server acknowledge at the old rate. The simplest policy is to apply the stored rate on the next coordinated restart. For a live change, arrange a quiet interval with the master after it receives the acknowledgement. Calling `waitTxComplete()` inside the handler cannot confirm that reply. The Server builds it only after the handler returns.

Getters are also available:

```cpp
uint32_t baud   = uart.getBaudrate();  // Current baud rate
uint32_t config = uart.getConfig();    // Current packed config flags
```

Since `getConfig()` and `getBaudrate()` return plain integers, they can be saved to non-volatile storage (NVS, EEPROM, Flash) and restored on boot - useful for devices that allow serial settings to be changed at runtime (e.g. over Modbus).


## ModbusHAL::TCP - TCP socket driver

### Features

* Native ESP-IDF socket handling with event-driven architecture
* Automatic connection management and reconnection logic
* Support for both client and server modes

### Usage pattern

#### Legacy usage: TCP - Traditional approach (Arduino style)

```cpp
// Parameters
uint16_t TCP_SERVER_PORT = 502;                         // Local server port
IPAddress TCP_CLIENT_IP = IPAddress(192, 168, 1, 100);  // Remote server IP address
uint16_t TCP_CLIENT_PORT = 502;                         // Remote server port

// TCP server
EthernetServer tcpServer(TCP_SERVER_PORT);
tcpServer.begin();

// TCP client
EthernetClient tcpClient;
tcpClient.connect(TCP_CLIENT_IP, TCP_CLIENT_PORT);
```

#### TCP - EZModbus approach (Arduino & ESP-IDF, same API)

```cpp
// Parameters
uint16_t TCP_SERVER_PORT = 502;               // Local server port
const char* TCP_CLIENT_IP = "192.168.1.100";  // Remote server IP address
uint16_t TCP_CLIENT_PORT = 502;               // Remote server port

// TCP server
ModbusHAL::TCP tcpServer(TCP_SERVER_PORT);
if (!tcpServer.begin()) return;

// TCP client
ModbusHAL::TCP tcpClient(TCP_CLIENT_IP, TCP_CLIENT_PORT);
if (!tcpClient.begin()) return;
```

A TCP Client requires a dotted IPv4 address and a nonzero port. DNS names and `0.0.0.0` are rejected. Startup attempts a connection for up to five seconds. A valid configuration can start even when the peer is offline. Check `isClientConnected()` for connection status. The next request can trigger a reconnect.

The HAL TCP objects are then passed to Modbus interfaces:

```cpp
ModbusInterface::TCP tcp(tcpServer, Modbus::SERVER);
// or
ModbusInterface::TCP tcp(tcpClient, Modbus::CLIENT);
```

!!! note
    * The HAL must outlive the interface using it: destroy the interface first, then stop or destroy the HAL.
    * `stop()` and the interface destructor wait for their task to finish, which can take up to about 1 second (several seconds if a client reconnection is in progress).
    * Never call them from a Modbus callback: the callback runs in the task they are waiting for.
