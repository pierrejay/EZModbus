# API Reference

Start the HAL once and check its result. Then call `begin()` on the Client, Server or Bridge. It starts the interface if needed. Application and interface `begin()` calls are idempotent after success. Repeating HAL startup while the driver is running fails.

Configure and destroy components from an application task. Stop new calls before teardown. Destroy applications first, then interfaces, then HALs. Keep callback contexts and Word storage alive throughout their use.

`[[nodiscard]]` asks the compiler to warn about unchecked results. Use `-Werror=unused-result` with GCC or Clang to make these diagnostics build errors.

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

| Limit in `Modbus` | Value |
| --- | --- |
| `MAX_REGISTERS_READ` / `MAX_REGISTERS_WRITE` | 125 / 123 |
| `MAX_COILS_READ` / `MAX_COILS_WRITE` | 2000 / 1968 |
| `FRAME_DATASIZE` | 125 words |
| `MAX_SLAVE_ID` | 247 on RTU |
| `MAX_REG_ADDR` | 65535 |

`isBroadcastId(id)` tests for the value zero. Only serial links give it broadcast semantics. See [Unit ID routing](302-modbus-bridge.md#bridge-configuration).

## HAL Layer

### UART/RS485 Driver

Use `SERIAL_*` with an Arduino `HardwareSerial`. Use `UART::CONFIG_*` or `makeConfig()` with a port number, `IDFConfig` and runtime `setConfig()`. The baud range is 300 to 5,000,000 subject to hardware limits. Change settings between transactions. The RTU task owns the UART event queue and data stream while running.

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

        // Lifecycle
        [[nodiscard]] esp_err_t begin(QueueHandle_t* outEventQueue = nullptr, int intrAllocFlags = 0); // Optionally returns the driver's event queue
        [[nodiscard]] esp_err_t end(); // ESP_ERR_INVALID_STATE while an RTU interface is attached

        // Direct I/O when using the UART independently
        [[nodiscard]] int read(uint8_t* dst, size_t len, TickType_t wait = pdMS_TO_TICKS(READ_TIMEOUT_MS));
        [[nodiscard]] size_t write(const uint8_t* data, size_t len);
        int available() const;
        [[nodiscard]] esp_err_t flush_input();
        [[nodiscard]] esp_err_t getBufferedDataLen(size_t* size) const;
        [[nodiscard]] esp_err_t waitTxComplete(TickType_t timeout = pdMS_TO_TICKS(WRITE_TIMEOUT_MS)) const;

        // Runtime configuration
        uint32_t getBaudrate() const;
        [[nodiscard]] esp_err_t setBaudrate(uint32_t baud);
        uint32_t getConfig() const;
        [[nodiscard]] esp_err_t setConfig(uint32_t config);
        [[nodiscard]] esp_err_t setParity(uart_parity_t parity);
        [[nodiscard]] esp_err_t setStopBits(uart_stop_bits_t stopBits);
        [[nodiscard]] esp_err_t setDataBits(uart_word_length_t dataBits);
        static constexpr uint32_t makeConfig(
            uart_word_length_t data,
            uart_parity_t parity,
            uart_stop_bits_t stop);

        // Port and RS485 helpers
        uart_port_t getPort() const;
        [[nodiscard]] esp_err_t setRS485Mode(bool enable);
        bool isSoftDE() const;
    };
}
```

### TCP Socket Driver

A client requires a nonzero port and an IPv4 destination with four decimal octets and no leading zeros. Hostnames, abbreviated addresses and `0.0.0.0` are rejected. Initial connection can take up to five seconds by default. Startup can succeed while the peer is offline. The next request attempts to reconnect. `isClientConnected()` reports the current connection state. Always check the request result.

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
        [[nodiscard]] bool begin();                     // Initialize from constructor mode
        [[nodiscard]] bool beginServer(uint16_t port, uint32_t ip = INADDR_ANY);
        [[nodiscard]] bool beginClient(const char* serverIP, uint16_t port);
        void stop();

        // Status
        size_t getActiveSocketCount();
        bool isServerRunning() const;
        bool isClientConnected();
        CfgMode getMode() const;
    };
}
```

## Interface Layer

### Common Interface API

A server callback receives a borrowed Frame and its `exchangeId`. Pass the same ID back with the reply. A TCP interface supports one responder and passive observers. The limit is five registrations in total. `removeRcvCallbacks(ctx)` waits for dispatch to finish and removes **all** matches, including every null context if passed `nullptr`. Never call it from a callback on that interface.

`sendFrame(response, exchangeId)` encodes the response before returning. The caller can reuse the Frame immediately. `SUCCESS` means queued for transmission. Later wire failures appear in transport diagnostics. An error queues nothing.

| Custom TCP responder mistake | Result | Can I correct the reply? |
| --- | --- | --- |
| Missing `type = Modbus::RESPONSE` | `ERR_INVALID_MSG_TYPE` | Yes, while the exchange is open. |
| Unencodable response, such as a normal FC03 reply with `regCount = 0` | `ERR_INVALID_FRAME` | No. TCP releases the transaction immediately. |

The built-in Server constructs its own response. A handler returns a Modbus exception code. If the code is outside the supported set, the Server reports `SLAVE_DEVICE_FAILURE` (0x04) for an addressed request.

**Custom transports.** Dispatch requests with `notifyCallbacks(frame, exchangeId)`. For a deferred reply, `isExchangeOpen(id)` only checks the current state. TCP can close before `sendFrame()`. Call `watchExchange(id)` during dispatch to track disconnection. The TCP HAL must outlive the token.

Implement `getRxTxTaskHandle()` and `wakeExchange()` for a master. Service the shared queue on submission, transmission, reception and timeout. When `prepareTx()` succeeds, call `_exchanges.transmitted(sent, now, _extendedSlaveIds)` exactly once after the send attempt and before processing replies. Replies must match the requested ID and function.

- `_extendedSlaveIds` selects the addressing rules. Set it to `true` for TCP on both roles. Unit ID 0 then requires a reply. The default `false` reserves zero for silent serial broadcast writes.
- `_catchAllSlaveIds` controls server filtering and responder registration. Set it to `true` for a TCP server to accept all Unit IDs with a single responder. Changing this flag leaves the broadcast rules unchanged.

Master and Client deadlines round up to FreeRTOS ticks with a minimum of one tick, including for zero milliseconds.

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

        [[nodiscard]] virtual Result begin() = 0;
        // Server replies use the exchange ID received with the request.
        [[nodiscard]] virtual Result sendFrame(const Modbus::Frame& frame, uint32_t exchangeId) = 0;
        // Initiator requests enter the shared queue via Client or Bridge.
        virtual TaskHandle_t getRxTxTaskHandle();
        virtual bool isExchangeOpen(uint32_t exchangeId);
        bool onInterfaceTask();
        virtual Modbus::RequestToken watchExchange(uint32_t id);
        Modbus::Role getRole() const;
        static constexpr uint8_t MAX_RCV_CALLBACKS = 5;
        [[nodiscard]] Result setRcvCallback(RcvCallbackFn fn, void* ctx = nullptr);
        [[nodiscard]] Result setResponder(RcvCallbackFn fn, void* ctx); // Exclusive on catch-all interfaces
        void removeRcvCallbacks(void* ctx);    // Waits for a callback being called
    };
}
```

### ModbusInterface::RTU

`setSilenceTimeMs(ms)` selects a fixed interval of at least 1 ms, even for zero. `setSilenceTimeBaud()` restores automatic timing. Both return `ERR_CONFIG_FAILED` if the driver cannot apply the change.

```cpp
namespace ModbusInterface {
    class RTU : public IInterface {
    public:
        explicit RTU(ModbusHAL::UART& uart,
                     Modbus::Role role = Modbus::MASTER,
                     uint32_t responseMs = EZMODBUS_RESPONSE_TIMEOUT_MS);
        ~RTU() override;

        [[nodiscard]] Result begin() override;
        [[nodiscard]] Result setSilenceTimeMs(uint32_t silenceTimeMs);
        [[nodiscard]] Result setSilenceTimeBaud();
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

        [[nodiscard]] Result begin() override;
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

        [[nodiscard]] Result begin();

        // Blocking request. timeoutMs includes queueing and connection setup.
        [[nodiscard]] Result sendRequest(const Modbus::Frame& request, Modbus::Frame& response);

        // Async request.
        [[nodiscard]] Result sendRequest(const Modbus::Frame& request,
                           ResponseCallback cb,
                           void* userCtx = nullptr);

        // T = uint16_t for registers, bool or uint16_t for bits.
        // Helpers alone return ERR_EXCEPTION. rspExcep is cleared on all other results.
        template<typename T, typename Id>
        [[nodiscard]] Result read(Id slaveId,
                    RegisterType regType,
                    uint64_t startAddr,
                    uint64_t qty,
                    T* dst,
                    ExceptionCode* rspExcep = nullptr);

        template<typename T, typename Id>
        [[nodiscard]] Result write(Id slaveId,
                     RegisterType regType,
                     uint64_t startAddr,
                     uint64_t qty,
                     const T* src,
                     ExceptionCode* rspExcep = nullptr);
    };
}
```

| Call | Meaning of `SUCCESS` |
| --- | --- |
| `read` / `write` | The operation succeeded. A Modbus exception returns `ERR_EXCEPTION` and sets the optional detail. |
| `sendRequest(req, reply)` | A valid reply is available. Inspect `reply.exceptionCode`. |
| `sendRequest(req, callback, ctx)` | Accepted. The callback receives the final result and a borrowed reply, or a null pointer on failure. |

These results apply to addressed requests. A serial broadcast completes at transmission. Its raw reply is a local acknowledgement without data. Each Client has one slot. `ERR_BUSY` means the call could not start. `PENDING` marks an unfinished Exchange. `Exchange::CANCELLED` is internal to relays.

The blocking budget defaults to 1500 ms including queue time (`ERR_WAIT_TIMEOUT`). The interface waits 1000 ms by default after sending (`ERR_TIMEOUT`). A caller leaving after transmission cannot undo a write. The callback overload has no Client wait deadline. The callback runs on the interface task and can start before submission returns. Copy any data you need and keep the context alive until completion or Client destruction.

The helpers validate the integer ID, address and quantity before narrowing them to wire fields. Addresses range from 0 to 65535. Function-specific quantity limits still apply. RTU uses 1–247 for individual devices. **RTU writes to 0 broadcast to every device and complete on transmission without a reply.** RTU reads at 0 fail. TCP uses 0–255 and waits for replies at every ID. See [Bridge routing](302-modbus-bridge.md#bridge-configuration) before forwarding requests.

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
        uint8_t getSlaveId() const;
        template<class Id>
        [[nodiscard]] bool setSlaveId(Id id);
        static constexpr const char* toString(Result result);
    };
}
```

`setSlaveId(id)` waits for current handlers. Call it from an application task. Invalid IDs, including boolean values, leave the setting unchanged. An RTU binding limits the configured ID to 0–247. **Configuring a Server with ID 0 accepts all RTU addresses.** An incoming RTU write addressed to 0 is always silent. TCP accepts all Unit IDs independently of this setting.

Handlers run on the interface task and share one Server mutex. The default wait is unlimited. Zero requests an immediate attempt. Contention returns `SLAVE_DEVICE_BUSY` for addressed requests. Multi-word writes stop at the first handler error and retain earlier effects.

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

`Modbus::WordStore<N> store;` uses inline storage. `Modbus::WordStore store(n);` allocates once on the heap. Pass the store itself to the Server. `begin()` freezes its layout. A bit Word spans at most `Modbus::MAX_BIT_WORD_SIZE` (16) bits. Atomic cells hold one bit or one register.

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

        static constexpr size_t QUEUE_SIZE = EZMODBUS_BRIDGE_QUEUE_SIZE;
        static constexpr const char* toString(Result result);
        Bridge(ModbusInterface::IInterface& interface1,
               ModbusInterface::IInterface& interface2);

        [[nodiscard]] Result begin();
    };
}
```

Use one initiator and one server in either order. The Bridge owns `QUEUE_SIZE + 1` relay slots (five by default) and takes one turn per round alongside other initiators. [Routing at Unit ID zero](302-modbus-bridge.md#bridge-configuration) depends on both transports.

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
        BADC,     // 32-bit byte swap within each word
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
        [[nodiscard]] size_t getRegisters(uint16_t* dst, size_t dstSize) const;
        bool getCoil(size_t index) const;
        std::vector<bool> getCoils() const;
        [[nodiscard]] size_t getCoils(bool* dst, size_t dstSize) const;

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

        [[nodiscard]] size_t setFloat(float value, size_t regIndex,
                        ByteOrder order = ByteOrder::ABCD);
        [[nodiscard]] size_t setUint32(uint32_t value, size_t regIndex,
                         ByteOrder order = ByteOrder::ABCD);
        [[nodiscard]] size_t setInt32(int32_t value, size_t regIndex,
                        ByteOrder order = ByteOrder::ABCD);
        [[nodiscard]] size_t setUint16(uint16_t value, size_t regIndex,
                         ByteOrder order = ByteOrder::AB);
        [[nodiscard]] size_t setInt16(int16_t value, size_t regIndex,
                        ByteOrder order = ByteOrder::AB);

        [[nodiscard]] bool getFloat(float& target, size_t regIndex,
                      ByteOrder order = ByteOrder::ABCD) const;
        [[nodiscard]] bool getUint32(uint32_t& target, size_t regIndex,
                       ByteOrder order = ByteOrder::ABCD) const;
        [[nodiscard]] bool getInt32(int32_t& target, size_t regIndex,
                      ByteOrder order = ByteOrder::ABCD) const;
        [[nodiscard]] bool getUint16(uint16_t& target, size_t regIndex,
                       ByteOrder order = ByteOrder::AB) const;
        [[nodiscard]] bool getInt16(int16_t& target, size_t regIndex,
                      ByteOrder order = ByteOrder::AB) const;
    };
}
```

`regCount` counts logical bits or registers. For FC05 use a logical 0 or 1. The codec writes the wire value. Always set `slaveId` explicitly before sending a raw request. Check the range **before** assigning to this byte, since 256 would become 0.

- `setRegisters` and `setCoils` reject overflow. Empty lists and vectors clear the payload. Pointer overloads require a non-null pointer and positive length. Positioned setters keep `regCount` unchanged.
- `getRegisters(dst, size)` and `getCoils(dst, size)` return the count copied. The no-argument overloads allocate vectors.
- `Modbus::packRegisters` and `Modbus::packCoils` return a fixed array for aggregate initialization. They truncate at capacity. Set `regCount` separately.
- Use `AB` or `BA` for 16-bit values and `ABCD`, `CDAB`, `BADC` or `DCBA` for 32-bit values. Typed setters return the number of registers written or zero. Typed getters report success as a boolean.
- For a two-register handler buffer, `ModbusCodec::floatToRegisters(value, out)` and `ModbusCodec::registersToFloat(in)` use `ABCD` order.
