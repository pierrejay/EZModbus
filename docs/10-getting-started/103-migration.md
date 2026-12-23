# Upgrading EZModbus

Clients and Bridges can now take turns on the same RTU or TCP interface. **The upgrade steps are the same for applications using 1.2.1 or 2.0.0.**

Existing `read()`, `write()`, blocking `sendRequest(req, reply)`, Client callback calls and `Bridge(a, b)` still work. If you run a Server, declare its map before startup.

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

A TCP server interface accepts one responder, either a Server or a Bridge.

**Multiple writes stop at the first handler error.** Earlier writes remain applied. See the [complete Server example](../30-how-to-guides/301-modbus-server-slave.md).

## Client and Bridge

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
    If you implement `IInterface`, see the [transport changes](../30-how-to-guides/399-api-reference.md#common-interface-api).
