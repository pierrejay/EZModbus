# Modbus Server (Slave)

Declare the register map, pass it to the Server and call `begin()` after the HAL is ready. The interface task handles incoming requests. Your application can update values at any time using the synchronization appropriate to those values.

## Single-interface setup

This example exposes one writable setting, two limits that must be accessed together and a read-only temperature. The two limits share a handler so the application can check both values before changing either.

```cpp
#include <EZModbus.h>

using Modbus::Word;
using Modbus::RequestInfo;
using Modbus::ExceptionCode;

static std::atomic<uint16_t> mode{1};
static std::atomic<uint16_t> temperature{215}; // 21.5 degrees
static uint16_t limits[] = {10, 30};           // Used only by these handlers

ExceptionCode readLimits(const Word&, uint16_t* out, const RequestInfo&) {
    out[0] = limits[0];
    out[1] = limits[1];
    return Modbus::NULL_EXCEPTION;
}

ExceptionCode writeLimits(const Word&, const uint16_t* in, const RequestInfo&) {
    if (in[0] > in[1]) return Modbus::ILLEGAL_DATA_VALUE;
    limits[0] = in[0];
    limits[1] = in[1];
    return Modbus::NULL_EXCEPTION;
}

static constexpr Word words[] = {
    {Modbus::HOLDING_REGISTER, 3, mode},
    {Modbus::HOLDING_REGISTER, 4, 2, readLimits, writeLimits},
    {Modbus::INPUT_REGISTER,   0, temperature},
};
static_assert(Modbus::isValidWordTable(words));

extern ModbusInterface::RTU rtu; // Existing slave interface
Modbus::Server server(rtu, words, 7);

bool startAfterHalInit() {
    const auto result = server.begin();
    return result == Modbus::Server::SUCCESS;
}
```

A fixed table must be a nonempty `const` array. Sort first by type in this order, then by increasing address within each type.

1. `COIL`
2. `DISCRETE_INPUT`
3. `HOLDING_REGISTER`
4. `INPUT_REGISTER`

Addresses may repeat across different types. Overlaps within a type are invalid. Use `constexpr` and the optional `static_assert` above for a compile-time check. The Server also validates the map at startup. See the [Word limits](../20-core-concepts/203-modbus-word.md).

Keep the interfaces, table, cells and handler contexts alive until the Server is destroyed. Declare them before the Server in the same scope. Use static storage for a map created inside a setup function.

## Handler functions

The short form `{type, address, cell}` takes a `std::atomic<uint16_t>` for a register or an `std::atomic<bool>` for a bit. Inputs are read-only. Holding registers and coils are writable.

Use `{type, address, width, read, write, context}` for validation, conversion or a group of addresses. A read handler is required. Omit the write handler to make even a holding register or coil read-only. The optional context is a pointer to application data. Retrieve it with `word.ctx<T>()` using the exact original type. Pass `nullptr` for the write handler if only the reader needs a context.

Return `NULL_EXCEPTION` for success or a supported Modbus exception code on failure. An invalid code results in `SLAVE_DEVICE_FAILURE` (0x04). Broadcasts stay silent.

Both handlers receive the Word, the values and the request description. The values buffer holds exactly `word.nbRegs` elements. Read handlers fill it and write handlers receive a const view. Each bit occupies one element containing 0 or 1. The library handles wire packing. Never retain the values pointer or a reference to the request after returning.

### Where am I in the request?

`word` describes the entry. `req` describes the current request.

- `req.isFirst()`, `req.isLast()` and `req.isSingle()` count complete Words across the request, including those handled by other functions. A two-register Word can be the only Word.
- `req.wordIndex` starts at zero. `req.wordCount` counts all covered Words. The offset in registers or bits is `word.startAddr - req.startAddr`.
- `req.regCount` is the requested quantity. `req.functionCode()` distinguishes FC06 from FC16 with a quantity of one.
- `req.slaveId` is the received address. `req.isBroadcast()` distinguishes a silent RTU broadcast from TCP Unit ID zero.

For a read of holding registers 3–5 above, the limits handler receives index 1 of 2. Reading 4–5 alone makes all three predicates true. Reading just 4 fails before any handler runs.

## Building the map at startup

If the layout depends on startup configuration, use `Modbus::WordStore<32> store;` for 32 inline entries or `Modbus::WordStore store(32);` for one heap allocation. For a class member, spell out the dynamic specialization as `Modbus::WordStore<0> store{32};`. Both forms accept entries in any order. If allocation fails, `add()` and `freeze()` return `ERR_NO_MEMORY` unless the platform is configured to abort on heap exhaustion. Keep the store alive for the lifetime of the Server.

```cpp
// Alternative to the fixed table above, using the same handlers and cells.
static Modbus::WordStore<3> store;
Modbus::Server configured(rtu, store, 7);

Modbus::Server::Result configureOnce() {
    for (const auto& word : words) {
        const auto result = store.add(word);
        if (result != Modbus::Server::SUCCESS) return result;
    }
    return configured.begin();
}
```

Configure from one task. Each `add()` validates the Word and checks capacity. `begin()` calls `store.freeze()` to sort and check for overlap. Only a successful freeze publishes `store.table()`. Further additions return `ERR_WORD_FROZEN`. If an interface fails to start after that, retry `begin()` directly. Use `Modbus::Server::toString(result)` for diagnostics.

## Gaps and exceptions

By default, an undefined address returns `ILLEGAL_DATA_ADDRESS`. Pass `false` as the fourth argument, for example `Modbus::Server server(rtu, words, 7, false);`, to read gaps as zeros and skip them on writes. `req.hasGaps()` reports this case. Gaps never count as Words.

The Server checks the whole range and permissions first. Cutting through a Word or writing a read-only entry fails before any handler runs, even with gaps enabled.

Handlers run in increasing address order. **The first exception stops the request.** Earlier writes remain applied. A failing handler may itself have side effects. The reply contains the exception code without a failure index. Read back the state before deciding whether to retry. Never rely on `isLast()` for cleanup.

An unsupported function returns `ILLEGAL_FUNCTION`. A malformed quantity, byte count or coil value returns `ILLEGAL_DATA_VALUE`. Communication errors such as a bad RTU CRC are dropped.

## Multi-interface setup

Use `Modbus::Server server({&rtu, &tcp}, words, 7);` to share a map. The limit is two interfaces by default. Initialize each HAL first. The Server registers all callbacks before starting the interfaces. During startup addressed requests receive `SLAVE_DEVICE_BUSY` and RTU broadcasts are ignored. Failed startup removes the Server's callbacks. Interfaces that already started keep running. On a shared interface, `ERR_BUSY` can mean a callback was running during registration. Retry `begin()` from the application task after it returns. If another responder owns the TCP interface, release that claim first.

Handlers run on the calling interface task. A mutex serializes all handlers of this Server across interfaces. Application tasks accessing the same data must synchronize separately. Keep handlers short and check [task stack usage](../40-additional-resources/402-memory-and-system-resources.md) with your own workload.

The fifth constructor argument is the mutex timeout in milliseconds. The default `UINT32_MAX` waits indefinitely. Zero tries once. On contention a timed-out request receives `SLAVE_DEVICE_BUSY`, except for silent broadcasts. A closed TCP exchange is discarded before invoking handlers.

### Changing the Slave ID at runtime

Use `server.setSlaveId(42)` from an application task. It waits for active handlers and returns `false` if an interface rejects the ID. Check wider values before passing them as a `uint8_t` ID. Never change the ID or destroy the Server from its handlers.

On RTU, configure a distinct ID from 1 to 247 for each Server on the bus. Setting the Server’s ID to 0 makes it answer every individual address. A write **received** at address 0 is a silent broadcast regardless of the configured ID. Reads at 0 are ignored.

## Unit ID for Modbus TCP

An EZModbus TCP Server accepts every [Unit ID](../20-core-concepts/201-modbus-protocol-features.md#slave-ids-unit-ids-and-broadcasts) from 0 to 255 and echoes it in the reply. In a handler, use `req.isBroadcast()` to detect a serial broadcast. A TCP request with `req.slaveId == 0` still gets a reply.

When one Server shares a map over RTU and TCP, the configured ID must fit the RTU range (0–247). It filters only RTU requests. A second Server or Bridge cannot claim the same TCP server interface. Passive receive callbacks can still observe frames.

Several TCP connections can use one Server. A second pending request on the same connection receives `SLAVE_DEVICE_BUSY`. See [coupling components](303-coupling-modbus-components.md) for shared interfaces.
