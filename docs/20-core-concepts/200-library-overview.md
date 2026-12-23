# Library overview

## Basic flow

![Library flow](../99-assets/lib_flowchart.png)

Once initialized, the library handles all the low-level details:

* TX/RX tasks manage communication timing and framing
* Callbacks inform your application when data arrives
* No polling required - everything runs in background tasks

## Features

* **Dual-Mode Transport**
    * **Modbus RTU** over RS-485 via UART, optional DE/RE control
    * **Modbus TCP** over WiFi/Ethernet/netif (ESP32), Ethernet (Pico + CH9120)
* **Flexible Application Layer**
    * **Client**: blocking reads and writes or asynchronous requests with a response callback
    * **Server**: direct‐pointer or callback register access, automatic validation and exception handling
    * **Bridge**: link any two interfaces (RTU↔︎TCP, RTU↔︎RTU, TCP↔︎TCP) for transparent proxying
* **Standards Compliance**
    * 3.5-character silent intervals for RTU, broadcast rules, exception code semantics
    * Full coverage of all common Modbus Function Codes (0x01–0x10)
* **Memory Approach**
    * Zero dynamic allocation by default
    * Dynamic allocations optional: Server can use stack or controlled (no reallocations at runtime) heap storage for Modbus registers.
* **Examples & Unity test suite**
    * Native tests for codec
    * Hardware loopback tests for interface & application layers

## Namespaces & components

```cpp
// Core & application components
namespace Modbus {
    class Client;                   // Master device implementation
    class Server;                   // Slave device implementation  
    class Bridge;                   // Interface bridge/proxy
    
    struct Frame;                   // Modbus message abstraction
    struct FrameMeta;               // Frame metadata (internal)
    struct Word;                    // Register abstraction (Server)
    
    class IWordStore;               // Abstract register storage
    class StaticWordStore<N>;       // Stack-based register storage
    class DynamicWordStore;         // Heap-based register storage
    
    enum RegisterType;              // COIL, DISCRETE_INPUT, HOLDING_REGISTER...
    enum FunctionCode;              // READ_COILS, WRITE_REGISTER...
    enum ExceptionCode;             // ILLEGAL_FUNCTION, SLAVE_DEVICE_BUSY...
    enum Role;                      // CLIENT/MASTER, SERVER/SLAVE
    
    namespace Debug { /* ... */ }   // Debug logging utilities
    class Logger;                   // Safe log sink
}

// Frame encoding/decoding
namespace ModbusCodec {
    namespace RTU { /* ... */ }     // RTU frame codec
    namespace TCP { /* ... */ }     // TCP frame codec
}

// Transport layer management
namespace ModbusInterface {
    class IInterface;               // Abstract transport interface
    class RTU;                      // Modbus RTU over UART/RS485
    class TCP;                      // Modbus TCP over sockets
}

// Hardware abstraction layer
namespace ModbusHAL {
    class UART;                     // UART/RS485 driver
    class TCP;                      // TCP socket driver
}

// Internal FreeRTOS utilities & types (kept out of the global namespace,
// aliased in the namespaces above, e.g. Modbus::TIME_MS() or Modbus::ByteBuffer)
namespace ModbusTypeDef {
    class Mutex;                    // RAII mutex wrapper
    class Lock;                     // RAII lock guard
    class BinarySemaphore;          // Binary semaphore wrapper
    class ByteBuffer;               // Vector-like binary data handler
    TIME_MS(), TIME_US();           // Time since boot
    WAIT_MS(), WAIT_US();           // Delays
}
```

## Creating & destroying objects at runtime

Usually, the HAL, interface & application objects live for the whole program and there is nothing to care about. If you create & destroy them at runtime, follow these rules:

* Each layer must outlive the ones using it: destroy the applications (Client, Server, Bridge) first, then the interface, then the HAL. Objects declared in this order in the same scope are destroyed in the reverse order automatically.
* Destroy a requester after its external calls have returned. Its destructor removes queued work and waits for an active callback. A committed transmission may continue. Interface destruction joins the task and can take several seconds during TCP connection setup.
* Never destroy an object from a callback (response, request handler, TX result or timeout), even another object's: hand the destruction over to an application task, without waiting for it. Nor while another task may still use it (e.g. sending requests).
