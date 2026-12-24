# API Reference

Summary of the main EZModbus types and APIs used in application code, organized by component.

This page focuses on the public, user-facing API. Low-level hooks used internally by the built-in interfaces are intentionally omitted unless they are useful for normal application integration.

## Core Types & Enums

```cpp
namespace Modbus {
    // Register types
    enum RegisterType {
        NULL_RT = 0,            // Invalid/null register type
        COIL,                   // Read/write binary outputs
        DISCRETE_INPUT,         // Read-only binary inputs
        HOLDING_REGISTER,       // Read/write 16-bit registers
        INPUT_REGISTER          // Read-only 16-bit registers
    };

    // Function codes
    enum FunctionCode : int {
        NULL_FC = 0x00,
        READ_COILS                 = 0x01,
        READ_DISCRETE_INPUTS       = 0x02,
        READ_HOLDING_REGISTERS     = 0x03,
        READ_INPUT_REGISTERS       = 0x04,
        WRITE_COIL                 = 0x05,
        WRITE_REGISTER             = 0x06,
        WRITE_MULTIPLE_COILS       = 0x0F,
        WRITE_MULTIPLE_REGISTERS   = 0x10,
        NB_FC
    };

    // Exception codes
    enum ExceptionCode : int {
        NULL_EXCEPTION         = 0x00,
        ILLEGAL_FUNCTION       = 0x01,
        ILLEGAL_DATA_ADDRESS   = 0x02,
        ILLEGAL_DATA_VALUE     = 0x03,
        SLAVE_DEVICE_FAILURE   = 0x04,
        ACKNOWLEDGE            = 0x05,
        SLAVE_DEVICE_BUSY      = 0x06,
        NEGATIVE_ACKNOWLEDGE   = 0x07,
        MEMORY_PARITY_ERROR    = 0x08,
        GATEWAY_PATH_UNAVAILABLE                = 0x0A,
        GATEWAY_TARGET_DEVICE_FAILED_TO_RESPOND = 0x0B,
        NB_EC
    };

    // Message type
    enum MsgType {
        NULL_MSG,
        REQUEST,
        RESPONSE
    };

    // Device roles
    enum Role {
        SLAVE = 0,
        SERVER = SLAVE,
        MASTER = 1,
        CLIENT = MASTER
    };

    // Helpers
    const char* toString(RegisterType type);
    const char* toString(FunctionCode fc);
    const char* toString(ExceptionCode ec);
    const char* toString(MsgType type);
    bool isValid(RegisterType type);
    bool isValid(FunctionCode fc);
    bool isValid(ExceptionCode ec);
    bool isValid(MsgType type);
    bool isValid(Role role);
    RegisterType toRegisterType(FunctionCode fc);
    bool isBroadcastId(uint8_t slaveId);
}
```

## HAL Layer

### UART/RS485 Driver

```cpp
namespace ModbusHAL {
    class UART {
    public:
        // Serial config constants (data bits / parity / stop bits)
        // Format: CONFIG_<data><parity><stop>
        // Available for 5, 6, 7 and 8 data bits, N/E/O parity, 1/2 stop bits.
        static constexpr uint32_t CONFIG_8N1;
        static constexpr uint32_t CONFIG_8E1;
        static constexpr uint32_t CONFIG_8O1;
        static constexpr uint32_t CONFIG_8N2;
        static constexpr uint32_t CONFIG_8E2;
        static constexpr uint32_t CONFIG_8O2;

        #if defined(ARDUINO_ARCH_ESP32)
        struct ArduinoConfig {
            HardwareSerial& serial = Serial0;
            uint32_t baud = 115200;
            uint32_t config = SERIAL_8N1;
            int rxPin = UART_PIN_NO_CHANGE;
            int txPin = UART_PIN_NO_CHANGE;
            int dePin = -1;              // -1 disables RS485 direction control
        };
        #endif

        struct IDFConfig {
            uart_port_t uartNum = UART_NUM_0;
            uint32_t baud = 115200;
            uint32_t config = CONFIG_8N1;
            int rxPin = UART_PIN_NO_CHANGE;
            int txPin = UART_PIN_NO_CHANGE;
            int dePin = -1;              // -1 disables RS485 direction control
        };

        #if defined(ARDUINO_ARCH_ESP32)
        using Config = ArduinoConfig;
        #else
        using Config = IDFConfig;
        #endif

        // Constructors
        UART(uart_port_t uartNum,
             uint32_t baud,
             uint32_t config = CONFIG_8N1,
             int rxPin = UART_PIN_NO_CHANGE,
             int txPin = UART_PIN_NO_CHANGE,
             int dePin = -1);
        explicit UART(const IDFConfig& cfg);

        #if defined(ARDUINO_ARCH_ESP32)
        UART(HardwareSerial& serial,
             uint32_t baud,
             uint32_t config,
             int rxPin,
             int txPin,
             int dePin = -1);
        explicit UART(const ArduinoConfig& cfg);
        #endif

        ~UART();

        // Lifecycle (a failed begin() leaves the object unchanged)
        esp_err_t begin(QueueHandle_t* outEventQueue = nullptr, int intrAllocFlags = 0); // Optionally returns the driver's event queue
        void end();

        // Runtime configuration
        uint32_t getBaudrate() const;
        esp_err_t setBaudrate(uint32_t baud);
        uint32_t getConfig() const;
        esp_err_t setConfig(uint32_t config);
        esp_err_t setParity(uart_parity_t parity);
        esp_err_t setStopBits(uart_stop_bits_t stopBits);
        esp_err_t setDataBits(uart_word_length_t dataBits);
        static constexpr uint32_t makeConfig(
            uart_word_length_t data,
            uart_parity_t parity,
            uart_stop_bits_t stop);

        // Port and RS485 helpers
        uart_port_t getPort() const;
        esp_err_t setRS485Mode(bool enable);
        bool isSoftDE() const;
    };
}
```

### TCP Socket Driver

Initialized from application code, then handed to the Interface layer.

```cpp
namespace ModbusHAL {
    class TCP {
    public:
        enum CfgMode { UNINIT, SERVER, CLIENT };

        TCP();                            // Default, call beginServer/beginClient
        explicit TCP(uint16_t serverPort);
        TCP(const char* serverIP, uint16_t port);
        ~TCP();

        TCP(const TCP&) = delete;
        TCP& operator=(const TCP&) = delete;

        // Lifecycle
        bool begin();                     // Initialize from constructor mode
        bool beginServer(uint16_t port, uint32_t ip = INADDR_ANY);
        bool beginClient(const char* serverIP, uint16_t port);
        void stop();

        // Status
        size_t getActiveSocketCount();
        bool isServerRunning() const;
        bool isClientConnected();
        bool isReady();
        CfgMode getMode() const;
    };
}
```

## Interface Layer

### Common Interface API

**For custom transports.** Since 2.0.0, server receive callbacks carry an `exchangeId`. Pass it through `notifyCallbacks(frame, exchangeId)` and return it with the reply in `sendFrame()`.

`sendFrame(response, exchangeId)` encodes the response before returning. The caller can reuse the Frame immediately. `SUCCESS` means queued for transmission. Later wire failures appear in transport diagnostics. An error queues nothing. On `ERR_INVALID_FRAME`, discard the reply. TCP releases the transaction immediately.

On the master side, the shared request queue replaces `claimExchange()`, `release()` and `abortCurrentTransaction()`. Implement `getRxTxTaskHandle()` and `wakeExchange()` so the interface task can service the queue on submission, transmission, reception and timeout.

Master replies must match the requested slave ID and function code. In 2.0.0, a custom master could set `_catchAllSlaveIds` to accept a different ID. This flag now applies only to server requests. A mismatched reply is ignored while the master waits for a matching response.

```cpp
namespace ModbusInterface {
    using RcvCallbackFn = void (*)(const Modbus::Frame& frame, uint32_t exchangeId, void* ctx);

    class IInterface {
    public:
        enum Result {
            SUCCESS,
            NODATA,
            ERR_INIT_FAILED,
            ERR_INVALID_FRAME,
            ERR_BUSY,
            ERR_RX_FAILED,
            ERR_SEND_FAILED,
            ERR_INVALID_MSG_TYPE,
            ERR_INVALID_TRANSACTION_ID,
            ERR_TIMEOUT,
            ERR_INVALID_ROLE,
            ERR_ADD_CALLBACK_BUSY,
            ERR_TOO_MANY_CALLBACKS,
            ERR_NO_CALLBACKS,
            ERR_NOT_INITIALIZED,
            ERR_CONNECTION_FAILED,
            ERR_CONFIG_FAILED
        };

        virtual ~IInterface() = default;

        virtual Result begin() = 0;
        // Server replies use the exchange ID received with the request.
        virtual Result sendFrame(const Modbus::Frame& frame, uint32_t exchangeId) = 0;
        virtual bool isReady() = 0;
        // Initiator requests enter the shared queue via Client or Bridge.
        virtual TaskHandle_t getRxTxTaskHandle();
        virtual Modbus::RequestToken watchExchange(uint32_t id);
        Modbus::Role getRole() const;
        Result setRcvCallback(RcvCallbackFn fn, void* ctx = nullptr);
        Result setResponder(RcvCallbackFn fn, void* ctx); // Exclusive on catch-all interfaces
        void removeRcvCallbacks(void* ctx);    // Waits for a callback being called
    };
}
```

### ModbusInterface::RTU

```cpp
namespace ModbusInterface {
    class RTU : public IInterface {
    public:
        explicit RTU(ModbusHAL::UART& uart,
                     Modbus::Role role = Modbus::MASTER,
                     uint32_t responseMs = EZMODBUS_RESPONSE_TIMEOUT_MS);
        ~RTU() override;

        Result begin() override;
        Result setSilenceTimeMs(uint32_t silenceTimeMs);
        Result setSilenceTimeBaud();
        bool isReady() override;
    };
}
```

### ModbusInterface::TCP

```cpp
namespace ModbusInterface {
    class TCP : public IInterface {
    public:
        explicit TCP(ModbusHAL::TCP& hal, Modbus::Role role,
                     uint32_t responseMs = EZMODBUS_RESPONSE_TIMEOUT_MS);
        ~TCP() override;

        Result begin() override;
        bool isReady() override;
    };
}
```

## Application Layer

### Modbus Client (Master)

```cpp
namespace Modbus {
    class Client {
    public:
        using Result = Exchange::Result;
        // Client constants include SUCCESS, PENDING, ERR_BUSY, ERR_INVALID_FRAME,
        // ERR_TX_FAILED, ERR_INVALID_RESPONSE, ERR_TIMEOUT, ERR_WAIT_TIMEOUT,
        // ERR_CONNECTION_LOST, ERR_EXCEPTION, ERR_NOT_INITIALIZED and ERR_INIT_FAILED.
        static constexpr const char* toString(Result result);

        using ResponseCallback = void (*)(Result result,
                                          const Modbus::Frame* response,
                                          void* userCtx);

        Client(ModbusInterface::IInterface& interface,
               uint32_t timeoutMs = DEFAULT_REQUEST_TIMEOUT_MS);
        ~Client();

        Result begin();
        bool isReady();

        // Blocking request. timeoutMs includes queueing and connection setup.
        Result sendRequest(const Modbus::Frame& request, Modbus::Frame& response);

        // Async request.
        Result sendRequest(const Modbus::Frame& request,
                           ResponseCallback cb,
                           void* userCtx = nullptr);

        // T = uint16_t for registers, bool or uint16_t for bits.
        // Helpers alone return ERR_EXCEPTION. rspExcep is cleared on all other results.
        template<typename T, typename Id>
        [[nodiscard]] Result read(Id slaveId,
                    RegisterType regType,
                    uint16_t startAddr,
                    uint16_t qty,
                    T* dst,
                    ExceptionCode* rspExcep = nullptr);

        template<typename T, typename Id>
        [[nodiscard]] Result write(Id slaveId,
                     RegisterType regType,
                     uint16_t startAddr,
                     uint16_t qty,
                     const T* src,
                     ExceptionCode* rspExcep = nullptr);
    };
}
```

The helpers check the integer ID before narrowing it to a byte. RTU uses 1–247 for individual devices. **RTU writes to 0 broadcast to every device and complete on transmission without a reply.** RTU reads at 0 fail. TCP uses 0–255 and waits for replies at every ID. See [Bridge routing](302-modbus-bridge.md#bridge-configuration) before forwarding requests.

### Modbus Server (Slave)

`Map&` accepts a const array of Words or a mutable `WordStore`. An explicit numeric ID precedes the optional strict flag. See the [Server guide](301-modbus-server-slave.md) for lifecycle and error handling.

```cpp
namespace Modbus {
    enum class ServerResult {
        SUCCESS, ERR_WORD_INVALID, ERR_WORD_UNSORTED, ERR_WORD_OVERLAP,
        ERR_WORD_EMPTY, ERR_WORD_OVERFLOW, ERR_WORD_FROZEN, ERR_NO_MEMORY,
        ERR_BUSY, ERR_INIT_FAILED
    };

    class Server {
    public:
        using Result = ServerResult; // Also available as Server::SUCCESS, etc.
        static constexpr size_t MAX_INTERFACES = EZMODBUS_SERVER_MAX_INTERFACES;
        static constexpr uint32_t DEFAULT_REQ_MUTEX_TIMEOUT_MS = EZMODBUS_SERVER_REQ_MUTEX_TIMEOUT_MS;
        template<class Map, class Id = int>
        Server(ModbusInterface::IInterface& source, Map& map, Id id = 1,
               bool strict = true, uint32_t timeoutMs = DEFAULT_REQ_MUTEX_TIMEOUT_MS);
        template<class Map, class Id = int>
        Server(std::initializer_list<ModbusInterface::IInterface*> sources,
               Map& map, Id id = 1, bool strict = true,
               uint32_t timeoutMs = DEFAULT_REQ_MUTEX_TIMEOUT_MS);

        [[nodiscard]] Result begin();
        bool isBusy();
        uint8_t getSlaveId() const;
        bool setSlaveId(uint32_t id);
        static constexpr const char* toString(Result result);
    };
}
```

### Word Store API

```cpp
namespace Modbus {
    struct RequestInfo {
        uint16_t startAddr, regCount, wordIndex, wordCount;
        uint8_t fc, slaveId;
        bool gaps, broadcast;
        bool isFirst() const;
        bool isLast() const;
        bool isSingle() const;
        bool hasGaps() const;
        bool isBroadcast() const;
        FunctionCode functionCode() const;
    };

    struct Word;
    using ReadWordHandler = ExceptionCode (*)(const Word&, uint16_t*, const RequestInfo&);
    using WriteWordHandler = ExceptionCode (*)(const Word&, const uint16_t*, const RequestInfo&);

    struct Word {
        RegisterType type : 8;
        uint8_t nbRegs;
        uint16_t startAddr;
        ReadWordHandler read;
        WriteWordHandler write;
        void* userCtx;
        constexpr Word(RegisterType, uint16_t address, std::atomic<uint16_t>&);
        constexpr Word(RegisterType, uint16_t address, std::atomic<bool>&);
        constexpr Word(RegisterType, uint16_t address, uint16_t width,
                       ReadWordHandler, WriteWordHandler = nullptr, void* ctx = nullptr);
        template<class T> T* ctx() const;
        constexpr uint32_t end() const; // Exclusive
    };

    template<size_t N> constexpr bool isValidWordTable(const Word (&words)[N]);

    struct WordTable {
        const Word* data;
        size_t size;
        constexpr ServerResult validate() const;
    };
}
```

`Modbus::WordStore<N> store;` uses inline storage. `Modbus::WordStore store(n);` allocates once on the heap. Both expose the same methods.

| Method | Return value |
| --- | --- |
| `add(const Word&)` | `ServerResult` for one entry |
| `freeze()` | `ServerResult` after sorting and validating the map |
| `table() const &` | `WordTable` borrowing the frozen entries, empty until a successful freeze |

### Modbus Bridge (Proxy)

```cpp
namespace Modbus {
    class Bridge {
    public:
        enum Result {
            SUCCESS,
            ERR_INIT_FAILED
        };

        Bridge(ModbusInterface::IInterface& interface1,
               ModbusInterface::IInterface& interface2);

        Result begin();
    };
}
```

**Requirements:**

- Interfaces must have different roles, one `CLIENT`/`MASTER` and one `SERVER`/`SLAVE`.
- Bridge forwards requests/responses between interfaces.
- Supported combinations include RTU<->TCP, RTU<->RTU and TCP<->TCP.

## Common Type Aliases & Patterns

The examples commonly use type aliases for cleaner code:

```cpp
// HAL layer aliases
using UART = ModbusHAL::UART;
using UARTConfig = ModbusHAL::UART::Config;
using TCP = ModbusHAL::TCP;

// Interface layer aliases
using ModbusRTU = ModbusInterface::RTU;
using ModbusTCP = ModbusInterface::TCP;

// Application layer aliases
using ModbusClient = Modbus::Client;
using ModbusServer = Modbus::Server;
using ModbusBridge = Modbus::Bridge;
using ModbusFrame = Modbus::Frame;
using ModbusWord = Modbus::Word;
```

## Frame Structure

```cpp
namespace Modbus {
    enum class ByteOrder {
        AB,       // 16-bit big endian
        BA,       // 16-bit little endian
        ABCD,     // 32-bit big endian
        CDAB,     // 32-bit word swap
        BADC,     // 32-bit byte + word swap
        DCBA      // 32-bit little endian
    };

    struct Frame {
        MsgType type = NULL_MSG;
        FunctionCode fc = NULL_FC;
        uint8_t slaveId = 0;
        uint16_t regAddress = 0;
        uint16_t regCount = 0;
        std::array<uint16_t, FRAME_DATASIZE> data = {};
        ExceptionCode exceptionCode = NULL_EXCEPTION;

        void clear();
        void clearData(bool resetRegCount = true);

        uint16_t getRegister(size_t index) const;
        std::vector<uint16_t> getRegisters() const;
        size_t getRegisters(uint16_t* dst, size_t dstSize) const;
        bool getCoil(size_t index) const;
        std::vector<bool> getCoils() const;
        size_t getCoils(bool* dst, size_t dstSize) const;

        [[nodiscard]] bool setRegisters(const std::vector<uint16_t>& src);
        [[nodiscard]] bool setRegisters(const std::initializer_list<uint16_t>& src);
        [[nodiscard]] bool setRegisters(const uint16_t* src, size_t len);
        [[nodiscard]] bool setRegisters(const uint16_t* src, size_t len, size_t startRegIndex);

        [[nodiscard]] bool setCoils(const std::vector<bool>& src);
        [[nodiscard]] bool setCoils(const std::vector<uint16_t>& src);
        [[nodiscard]] bool setCoils(const std::initializer_list<bool>& src);
        [[nodiscard]] bool setCoils(const bool* src, size_t len);
        [[nodiscard]] bool setCoils(const uint16_t* src, size_t len);
        [[nodiscard]] bool setCoils(const std::vector<bool>& src, size_t startCoilIndex);
        [[nodiscard]] bool setCoils(const bool* src, size_t len, size_t startCoilIndex);

        size_t setFloat(float value, size_t regIndex,
                        ByteOrder order = ByteOrder::ABCD);
        size_t setUint32(uint32_t value, size_t regIndex,
                         ByteOrder order = ByteOrder::ABCD);
        size_t setInt32(int32_t value, size_t regIndex,
                        ByteOrder order = ByteOrder::ABCD);
        size_t setUint16(uint16_t value, size_t regIndex,
                         ByteOrder order = ByteOrder::AB);
        size_t setInt16(int16_t value, size_t regIndex,
                        ByteOrder order = ByteOrder::AB);

        bool getFloat(float& target, size_t regIndex,
                      ByteOrder order = ByteOrder::ABCD) const;
        bool getUint32(uint32_t& target, size_t regIndex,
                       ByteOrder order = ByteOrder::ABCD) const;
        bool getInt32(int32_t& target, size_t regIndex,
                      ByteOrder order = ByteOrder::ABCD) const;
        bool getUint16(uint16_t& target, size_t regIndex,
                       ByteOrder order = ByteOrder::AB) const;
        bool getInt16(int16_t& target, size_t regIndex,
                      ByteOrder order = ByteOrder::AB) const;
    };
}
```
