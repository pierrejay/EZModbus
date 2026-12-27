# Upgrading EZModbus

Clients and Bridges can now take turns on the same RTU or TCP interface. **The upgrade steps are the same for applications using 1.2.1 or 2.0.0.**

Check startup, send and configuration results. These calls are now `[[nodiscard]]`. Remove `isReady()` and `isBusy()` checks and handle the actual operation result, including `ERR_BUSY`. For TCP connection status use `isClientConnected()`.

## Check Client helpers first

**A refused `read()` or `write()` now returns `Client::ERR_EXCEPTION`**, even without the optional exception pointer. Previously this returned `SUCCESS`. Existing code that treats every error as a broken connection can now retry a rejected write or reconnect unnecessarily. Handle the exception first.

```cpp
uint16_t value{};
Modbus::ExceptionCode detail{};
auto result = client.read(1, Modbus::HOLDING_REGISTER, 12, 1, &value, &detail);
if (result == Modbus::Client::ERR_EXCEPTION) {
    // The device or gateway returned a Modbus exception. Inspect detail.
} else if (result != Modbus::Client::SUCCESS) {
    // Inspect the local or transport error before deciding whether to retry.
} else {
    // Use value here.
}
```

A failed read leaves the destination unchanged. The optional detail is `NULL_EXCEPTION` on all other results. Raw `sendRequest()` and Client callbacks still report transport success for a valid exception frame. Inspect its `exceptionCode`.

Use `uint16_t` buffers for registers and `bool` or `uint16_t` for bits. The helpers no longer clamp or truncate arithmetic values. For example, to read a signed register, read the raw word and decode it with `Frame::getInt16()`. For a float, read two registers and use `Frame::getFloat()` with the device’s byte order.

For `setCoils()` and `packCoils()`, change `{value}` to `{value != 0}` for integer variables. Lists such as `{1, 0}` now compile unambiguously. Check the return value of `setCoils()` and `setRegisters()` before sending.

## Server

Replace runtime registration with a table sorted by type and then by address. Keep updating the values as needed.

```cpp
static std::atomic<uint16_t> mode{1};
static constexpr Modbus::Word words[] = {
    {Modbus::HOLDING_REGISTER, 3, mode},
};
Modbus::Server server(rtu, words, 7);
```

- Replace volatile pointers with atomic cells. Use `bool` for bits and `uint16_t` for registers.
- Replace `addWord()`, `addWords()` and `clearAllWords()` with the table above or a [WordStore built at startup](../30-how-to-guides/301-modbus-server-slave.md#building-the-map-at-startup). Replace `StaticWordStore<N>` with `WordStore<N>` or `DynamicWordStore store(n)` with `WordStore store(n)` (as a class member, `WordStore<0> store{n}`). Keep your own data references for value access.
- For handlers use `{type, address, width, read, write, context}`. Both now take the Word first, the values second and `const RequestInfo&` last. Get the context from `word.ctx<T>()`.

Remove `EZMODBUS_SERVER_MAX_WORD_SIZE`. Bit Words span up to 16 bits.

A TCP server interface accepts one responder, either a Server or a Bridge.

**Multiple writes stop at the first handler error.** Earlier writes remain applied. See the [complete Server example](../30-how-to-guides/301-modbus-server-slave.md).

## UART and TCP startup

- Check the result of `UART::end()`. Destroy the attached RTU interface first or the call returns `ESP_ERR_INVALID_STATE` and the driver stays active.
- With `HardwareSerial`, use Arduino formats such as `SERIAL_8N1`. Unsupported formats now make `begin()` return `ESP_ERR_INVALID_ARG`. Keep `ModbusHAL::UART::CONFIG_8N1` for the port-number constructor and `setConfig()`.
- TCP client startup now rejects hostnames, `0.0.0.0`, port zero and ambiguous IPv4 strings. Use four decimal octets without leading zeros, such as `192.168.1.10`.

Live changes preserve automatic or manual RTU silence. Keep using the individual UART setters or `setConfig()` between transactions. The unused UART pattern detection methods were removed. See [runtime configuration](../20-core-concepts/205-hal-wrappers.md).

## Client and Bridge

Pass an integer ID to `read()` and `write()`. Convert enum IDs explicitly. Negative values and values above 255 now fail before conversion to a byte. Check raw IDs yourself before assigning `Frame::slaveId`.

**Check writes to address 0.** RTU still broadcasts them without confirmation. TCP Clients now wait for a reply at Unit ID 0, including for reads. The Bridge rejects TCP → RTU requests at zero with exception 0x0A and ignores RTU broadcasts to TCP. TCP → TCP treats zero as addressed. RTU → RTU forwards broadcast writes. Check [gateway routing](../30-how-to-guides/302-modbus-bridge.md#bridge-configuration) before upgrading.

| Previous code | What to do |
| --- | --- |
| `client.sendRequest(req, reply, &tracker)` | [`client.sendRequest(req, onReply, ctx)`](../30-how-to-guides/300-modbus-client-master.md#asynchronous-mode-with-response-callback-non-blocking) and remove the `Client::NODATA` polling loop. |
| `client.sendRequest(req, reply, nullptr)` | `client.sendRequest(req, reply)` |
| `Bridge(a, b, 500)` | `Bridge(a, b)` and set 500 ms on the [master interface](../30-how-to-guides/302-modbus-bridge.md#timeout-management). |
| `EZMODBUS_BRIDGE_TIMEOUT_MS` | `EZMODBUS_RESPONSE_TIMEOUT_MS` to set the default for all master interfaces. |
| `Client::ERR_TIMER_FAILURE` | Remove this case. The Client no longer uses a timer. |

## The Client can stop waiting while the bus stays busy

Previously, a Client timeout also released the bus. Now the Client decides how long to wait, and the interface owns the transaction.

- **Client** — a blocking call waits up to 1500 ms by default, including queue time. If it returns `ERR_WAIT_TIMEOUT` while the request is still queued, the interface skips it.
- **Interface** — once transmission is committed, the interface finishes the transaction even if the caller leaves. It waits up to 1000 ms after transmission by default (`ERR_TIMEOUT`). If the caller has left, the interface discards the reply.

With `Client(bus, 500)`, a silent device can still occupy the bus for 1000 ms. The next request may expire in the queue. Set the [interface timeout](../30-how-to-guides/300-modbus-client-master.md#setting-custom-request-timeout) to suit the slowest device on the bus.

The Client timeout only applies to blocking calls. Keep the [callback context](../30-how-to-guides/300-modbus-client-master.md#important-note-about-variable-lifetime) alive until the callback finishes or the Client destructor returns. Check the device state before retrying a timed-out write.

!!! note "Custom interfaces only"
    - Replace `claimExchange()`, `release()` and `abortCurrentTransaction()` with the shared Exchange queue. Remove the `isReady()` override.
    - Call `_exchanges.transmitted(sent, now, _extendedSlaveIds)`. Set `_extendedSlaveIds = true` for both TCP roles. `_catchAllSlaveIds` controls server filtering and responder registration.
    - Pass the received ID to `sendFrame(response, exchangeId)`. Remove the TX callback, its context and `waitTxCallbackDone()`. Client callbacks are unchanged.
    - An unencodable response returns `ERR_INVALID_FRAME` and queues nothing. To send an exception, construct a valid response Frame with `exceptionCode` set.
    - The RTU `buildException` helper, RTU `EXCEPTION_FRAME_SIZE` and `ModbusHAL::TCP::TCPMsg` were removed. RX queue storage is private.

    See the [interface contract](../30-how-to-guides/399-api-reference.md#common-interface-api).
