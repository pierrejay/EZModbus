# Modbus Client (Master)

The Modbus Client implements the master device role, initiating requests to slave devices and processing their responses. It offers both synchronous ("blocking") and asynchronous (non-blocking) operation modes to suit different application needs.

## Simple read/write helpers (recommended for simple use cases)

The easiest way to read or write Modbus registers and coils is using the `read()` and `write()` synchronous helper methods. These methods handle frame construction automatically and work with simple arrays.

### Basic usage

```cpp
// Read 5 holding registers starting at address 100
uint16_t registers[5];
Modbus::ExceptionCode excep;

auto result = client.read(1, Modbus::HOLDING_REGISTER, 100, 5, registers, &excep);

if (result == Modbus::Client::ERR_EXCEPTION) {
    // The peer returned a Modbus exception. Inspect excep.
} else if (result != Modbus::Client::SUCCESS) {
    // Local or transport failure. Inspect result.
} else {
    // Use the returned registers.
}

// Omit the detail pointer if you only need the result.
uint16_t coils[3] = {1, 0, 1};  // or bool coils[3] = {true, false, true};
result = client.write(1, Modbus::COIL, 50, 3, coils);
if (result == Modbus::Client::SUCCESS) {
    // The device acknowledged this unicast write.
}
```

A protocol exception always returns `ERR_EXCEPTION`. All other results clear the optional detail to `NULL_EXCEPTION`. Failed reads leave the destination unchanged. Broadcast writes have no device acknowledgement.

### Supported buffer types

Use `uint16_t` for holding and input registers. A `bool` register buffer returns `ERR_INVALID_FRAME` before submission. For coils and discrete inputs, use `bool` or `uint16_t`. Reads produce zero or one and any nonzero write sets a coil.

Other element types fail to compile. Use the Frame accessors for signed and floating-point values, with the byte order specified by your device.

### Under the hood

Both helpers build one local Frame and reuse it for the response. Allow space for this Frame on the calling task’s stack (268 bytes with the default settings).

## Synchronous mode ("blocking")

* Simpler to use - request and response in one function call
* Waits until the response arrives or a timeout occurs
* Perfect for sequential operations or simple applications

### Usage

If you need more control than the simple helpers provide, you can use the Frame-based API directly:

```cpp
Modbus::Frame request = { /* request details */ };
Modbus::Frame response;

auto result = client.sendRequest(request, response);

if (result == Modbus::Client::SUCCESS && response.exceptionCode == Modbus::NULL_EXCEPTION) {
    // Use the reply data here.
}
```

The calling task sleeps on the Client’s binary semaphore. The interface owns the transmit buffer. A blocking call copies a valid reply to the output Frame, which may be the same object as the request. Errors leave the output unchanged.

## Asynchronous mode with response callback (non-blocking)

The interface copies the request during submission. A return value of `SUCCESS` means the request was accepted. An immediate error produces no callback.

```cpp
auto result = client.sendRequest(request, [](Modbus::Client::Result status,
                                             const Modbus::Frame* reply, void*) {
    if (status != Modbus::Client::SUCCESS || !reply) return;
    if (reply->exceptionCode != Modbus::NULL_EXCEPTION) return;
    // Copy any values the application needs before returning.
});
if (result == Modbus::Client::ERR_BUSY) {
    // Defer this request until a later application cycle.
} else if (result != Modbus::Client::SUCCESS) {
    // Report the submission error here. No callback will follow.
}
```

The callback runs on the interface task and can start before `sendRequest` returns. It may submit the next asynchronous request on the same Client. The reply remains valid until the callback returns, including during resubmission. Transmission errors, invalid replies and timeouts provide a null pointer. A successful broadcast provides a synthetic acknowledgement once TX finishes.

### Using user context

Use a function pointer or a non-capturing lambda. Pass shared state through `userCtx`. This example stores the latest successful register value in an atomic cell.

```cpp
static std::atomic<uint16_t> temperature{0};

void onTemperature(Modbus::Client::Result result, const Modbus::Frame* reply, void* ctx) {
    if (result != Modbus::Client::SUCCESS || !reply) return;
    if (reply->exceptionCode != Modbus::NULL_EXCEPTION) return;
    static_cast<std::atomic<uint16_t>*>(ctx)->store(reply->getRegister(0));
}

bool startRead(Modbus::Client& client, const Modbus::Frame& request) {
    return client.sendRequest(request, onTemperature, &temperature) == Modbus::Client::SUCCESS;
}
```

### Callback execution context & considerations

Keep callbacks short. Offload logging, blocking I/O and heavy work to an application task. For callbacks with large local variables, measure the remaining stack and adjust `EZMODBUS_RTU_TASK_STACK_SIZE` or `EZMODBUS_TCP_RXTX_TASK_STACK_SIZE` in the [build settings](../40-additional-resources/401-settings-compile-flags.md).

## Important note about variable lifetime

Prepare the callback context before submitting. Keep it alive until the callback returns. Destroy the Client on an application task after external calls have returned. Its destructor withdraws pending requests and waits for a callback already committed to delivery. Withdrawn requests receive no callback. Once the destructor returns, no callback can run for this Client. Never destroy the Client from its own callback. The blocking timeout does not limit the lifetime of an asynchronous request. Destroy Clients and Bridges before their interfaces, then destroy the HALs.

## Managing multiple devices

Use different slave IDs for different devices. For concurrent callers, create one Client per caller on the same interface. Each owns one Exchange. The interface accepts eight waiting requests plus one transaction on the wire, shared with any Bridge. The next request can start before the previous blocking caller has collected its result.

Handle `ERR_BUSY` at submission. A blocking call from the same interface task also returns `ERR_BUSY`.

## Error handling and diagnostics

For raw requests, check the [Client result](../20-core-concepts/204-error-handling.md) first. On success, check the Modbus exception code before using any data.

## Handling broadcast requests

| ID on the wire | RTU Slave ID | TCP Unit ID |
| --- | --- | --- |
| 0 | Broadcast writes only (FC05, FC06, FC15, FC16). No reply. | Addressed reads and writes. Reply expected. |
| 1–247 | Addressed reads and writes. Reply expected. | Addressed reads and writes. Reply expected. |
| 248–255 | Reserved. The Client rejects these IDs and the Server ignores them. | Addressed reads and writes. Reply expected. |

Setting the [RTU Server’s own ID](301-modbus-server-slave.md#changing-the-slave-id-at-runtime) to 0 makes it answer every individual address from 1 to 247. Only the address on the wire determines whether a write is a broadcast. A TCP Server echoes the received Unit ID.

!!! warning "RTU address 0 writes to every device on the bus"
    Both `client.write(0, ...)` and a raw write request with `slaveId = 0` broadcast on RTU. Use addresses 1–247 for individual devices. Validate any configured address before assigning it to the 8-bit `Frame::slaveId` field.

The [Modbus serial specification, §2.1](https://www.modbus.org/file/secure/modbusoverseriallegacy.pdf#page=7) reserves address 0 for broadcast writes. A broadcast waits its turn. Success means transmission finished. Devices do not reply, so there is no confirmation that any device applied the write. The next queued request can start after the usual inter-frame silence. Allow extra processing time if your devices need it. A raw callback receives a local acknowledgement with the request metadata and an empty payload. Reads at address zero return `ERR_INVALID_FRAME`.

On TCP, Unit ID 0 is addressed. Reads and writes wait for a reply or an exception. For a direct TCP device, the [Modbus TCP guide, p. 23](https://www.modbus.org/docs/Modbus_Messaging_Implementation_Guide_V1_0b.pdf#page=23) recommends 255 and also accepts 0. Check the routing rules of third-party gateways before writing to zero. The [EZModbus Bridge](302-modbus-bridge.md#bridge-configuration) refuses to convert a TCP request to a serial broadcast.

## Setting custom request timeout

Set the response deadline on the interface and the blocking wait budget on each Client. By default, the interface waits 1000 ms after transmission and the Client waits 1500 ms from submission. The extra 500 ms allows for scheduling and transmission. A long queue, slow transmission or reconnect can still exhaust the Client budget first.

```cpp
ModbusInterface::RTU bus(uart, Modbus::MASTER, 300);
Modbus::Client fast(bus, 40);
Modbus::Client patient(bus, 1000);
// Initialize uart first, then call begin() on each Client.
```

The 40 ms budget includes time in the queue and any TCP reconnect. When the wait expires, the caller collects an already published result or gets `ERR_WAIT_TIMEOUT`.

**Treat an accepted request as potentially sent.** A timeout removes a request that is still queued. RTU commits to sending as soon as it prepares the frame, before waiting for bus silence. TCP checks again after connecting, just before sending. Once the interface commits, it can finish sending even if the caller has stopped waiting. A timeout alone cannot tell you whether the device applied a write. Check before retrying it.

The interface starts its 300 ms response deadline after transmission. A silent device produces `ERR_TIMEOUT`. Callback requests have only this response deadline. Their queue and connection times can exceed the Client’s blocking budget.

RTU has no transaction ID. An indistinguishable late response can satisfy a newer request. Allow for the slowest device on the bus. The interface checks read quantities and write echoes, and TCP additionally checks the connection and transaction ID.
