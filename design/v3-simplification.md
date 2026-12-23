# EZModbus V3 — what can we remove?

**Reviewed design · code baseline `90709a1` · [implementation and validation](#implementation-and-validation)**

The Client, Server and Bridge cover the intended use cases. A change earns its migration cost by preventing a concrete misuse, removing redundant state or delivering a measured saving. Repository searches describe in-tree usage only.

## Scope and order

| Priority | Proposal | Exit condition |
| --- | --- | --- |
| 1 | Fix live UART configuration | The first frame after a change uses the correct timing and direction |
| 2 | Remove TX completion callbacks | Replies and Bridge teardown retain no caller-owned TX state |
| 3 | Tighten Client helpers | Refused operations are visible and register conversions are explicit |
| 4 | Resolve Frame ambiguity | Two overloads removed, existing wire bytes and container semantics preserved |
| Alongside | Trim unused hooks and fix examples | Explicit startup and ownership remain intact |

**Client decision.** Implement the exception contract in section 3 first, independently of the buffer type restriction. Raw requests retain the transport contract.

Preserve HAL/interface/application composition, requester fairness, separate caller and wire deadlines, callback lifetimes, frozen Word maps, request context and partial writes. No new master classes, task layers, retries, polling service, futures, plugins or compatibility wrappers.

## 1. UART and RTU timing

Retain `setBaudrate`, `setParity`, `setStopBits`, `setDataBits`, `setConfig`, both Arduino and IDF configurations, hardware RS485 and software DE. Remove the unused pattern-detection pair after checking known downstream callers.

Before V3, [UART](../src/drivers/ModbusHAL_UART.cpp) restored the old RX symbol count and [RTU](../src/interfaces/ModbusRTU.cpp) cached TX silence in microseconds. The table shows the V3 thresholds for 8N1. The minimum silence uses 11 bits per character up to 19200 baud. The RX threshold rounds that interval up to whole symbols in the configured format.

| Baud change | Previous RX threshold | Required RX threshold | TX silence after change |
| --- | ---: | ---: | ---: |
| 115200 → 9600 | 21 symbols | 4 symbols | 4011 µs |
| 38400 → 115200 | 7 symbols | 21 symbols | 1750 µs |

The second case requires updating the symbol count even though the required silence stays at 1750 µs. A call to `uart.setBaudrate()` alone must update both timings.

- Change settings between transactions. The application coordinates peers and pauses traffic during a sequence of setters. A driver lock alone cannot protect an entire request and response.
- Refresh RX timing during successful reconfiguration, before the next byte can arrive. Preserve automatic timing versus a manual microsecond target. Keep one timing calculation shared by the driver and interface. Recompute the RX threshold under the configuration lock and have RTU read the effective gap before TX. A task that only notices changes on its next wake can miss the first frame. Avoid HAL pointers to RTU or callback registration. Test repeated setters even when the requested interval is unchanged.
- Separate the RTU silence target from the hardware symbol limit. ESP-IDF 5.5.7 divides the S3/C6 limit of 1023 bits by the configured symbol length. This gives 93 symbols for 8E1 and 85 for 8E2. The current cap of 101 can fail. Bound the threshold for each supported target and format, preserve the TX minimum and check driver errors. Verify high baud rates and long manual gaps on hardware.
- Serialize partial setters as one read-modify-write under the existing lock. Protect getters and the task's frame-gap snapshot without recursive locking. On TX drain timeout, leave hardware unchanged. On a later error, restore prior settings or explicitly require reinitialization. Respect `setRS485Mode(false)` across every setter, including C6 software DE.
- Budget TX completion from frame length, line format and baud, with bounded scheduling margin and overflow-safe tick conversion. A 255-byte 8N1 frame takes 1.0625 s at 2400 baud and 2.125 s at 1200. The current one-second timeout can release software DE too soon. Keep the driver's TX budget independent of Client and response deadlines.

Test before startup and at runtime. Cover both directions of both changes above, manual override, 8E1 and 8E2 near the limit, all setters, rejected values, faults after partial application, long low-baud frames and DE disable/re-enable. Check the first RX frame, physical TX gaps and DE release. Update the [HAL guide](../docs/20-core-concepts/205-hal-wrappers.md) to describe the actual runtime setters and remove the obsolete FIFO-reset explanation.

## 2. Reply submission

The V2 Bridge used TX completion for downstream requests. The current [Bridge](../src/apps/ModbusBridge.hpp) uses Exchange. Neither built-in responder consumes the optional [sendFrame](../src/interfaces/ModbusInterface.hpp) callback.

- Keep `sendFrame(const Frame& response, uint32_t exchangeId)` with a mandatory ID. Success means acceptance and ownership of encoded bytes. The caller can immediately reuse its Frame. Later wire failures remain transport diagnostics.
- Remove `TxResultCallback`, `waitTxCallbackDone()`, pending and running contexts, and redundant role/type checks after encoding. Preserve Client response callbacks, receive callbacks and Exchange completion. Custom interfaces must update their override. Check known users that depend on physical TX completion, particularly before changing baud.
- Preserve the fallback contract. `ERR_INVALID_FRAME` reports failure to encode the requested reply. A replacement `SLAVE_DEVICE_FAILURE` may already be queued and the TCP transaction consumed. Never infer permission to retry from this result.

Keep RTU master cleanup local to its task and server buffer release under the TX mutex. Exercise a Bridge reply concurrent with buffer release. Distinguish a full slot from a failed try-lock. Keep TCP socket I/O outside the mutex and preserve reply ordering, revocation and connection identity.

Replace callback-only tests with assertions on rejection, byte ownership, fallback versus outright rejection, full queues, duplicate replies, invalid IDs, failed sends, socket reuse and destruction with pending replies.

## 3. Client helpers

A host reproduction of [read()](../src/apps/ModbusClient.h) returned `SUCCESS` and left the old value intact after exception 0x02 when the optional exception pointer was omitted. The same contract hides refused writes.

**Accepted behavior change.** Return `ERR_EXCEPTION` from `read()` and `write()` on any Modbus exception, with or without the optional detail pointer. Set that output to `NULL_EXCEPTION` on all other exits, including argument errors. Keep the read destination untouched on failure. Mark the helpers `[[nodiscard]]`. Append the code to `Exchange::Result` and expose it via Client to preserve both result and callback aliases. Only the helpers emit it.

**Migration risk.** Code that handles every non-success as a communication error may now retry an illegal address or reconnect unnecessarily. Put this change first in the [migration guide](../docs/10-getting-started/103-migration.md). Update all five examples, quick start, error guide and Client reference in the same commit.

```cpp
Modbus::ExceptionCode exception{};
auto result = client.read(1, Modbus::HOLDING_REGISTER, 12, 1, &value, &exception);
if (result == Modbus::Client::ERR_EXCEPTION) {
    // The device refused the operation. Inspect exception.
} else if (result != Modbus::Client::SUCCESS) {
    // Inspect the local or transport failure before considering a retry.
} else {
    // The read supplied a valid value.
}
```

Raw `sendRequest` keeps transport semantics. Inspect the returned Frame for protocol exceptions. Asynchronous submission means accepted. A broadcast write has no device acknowledgement. Test both pointer forms, stale outputs, application refusal, transport failure, wait timeout and broadcast.

**Separate source break.** Restrict helper buffer types at compile time to `uint16_t` and `bool`. Preserve the [documented uint16_t coil buffers](../docs/30-how-to-guides/300-modbus-client-master.md) with nonzero meaning true. Reject bool register buffers before submission. Today a signed 16-bit read of `0xfffb` saturates to 32767 and writing −5 sends zero. Float buffers perform one conversion per register. Require explicit scaling or Frame conversions for multi-register values. Migrate the nine-type smoke test to supported round trips, negative compile checks and explicit signed and float conversion tests.

## 4. Frame and data conversion

Remove only the `initializer_list<uint16_t>` overloads of [setCoils and packCoils](../src/core/ModbusFrame.hpp). Keep the bool lists. A C++17 compile probe with these two overloads removed passed on both S3 and C6 ESP-IDF toolchains for `{true, false}`, `{1, 0}`, `{1}` and `{}`. Both rejected `{2, 0}` and `{-1, 0}`. Convert nonliteral integer values explicitly with `value != 0`.

Keep free packing, vectors, allocating getters and offset writes. Removing free packing alone affects four examples and 52 test occurrences. A forced migration to pointer/count can also replay stale values. An empty vector currently clears the count, while a rejected zero-length pointer call leaves the previous Frame intact. Mark bool setters `[[nodiscard]]`, check failure before sending and let whole-buffer setters establish the count.

Share packing code only where behavior stays identical. Test reused Frames, empty inputs, bounds, unused bits, unaligned coils and offset writes that preserve the count. Keep the codec's quantity checks, signed and floating-point accessors, byte orders and raw-register float helpers for Word handlers. Defer byte-order refactoring.

## 5. Startup, cleanup and release checks

Keep explicit roles and caller-owned HAL startup. A global Bridge needs roles before a default TCP HAL learns its mode in `setup()`. The caller owns interrupt flags and bind addresses. A second HAL start can fail. Never stop a shared HAL to roll back application startup. Check the four ignored HAL startup results in the PlatformIO Client and Bridge examples.

Remove the unused `TCPMsg` and hide TCP queue storage. Leave public transport result codes and configuration flags alone unless there is a concrete benefit to removing them. Keep both TCP tasks and the current layout. A Client-only build can evaluate `EZMODBUS_HAL_TCP_MAX_ACTIVE_SOCKETS=1` before considering a redesign. This setting also limits every server in the firmware.

For each accepted change, commit implementation, tests, migration and API reference together. Compare like-for-like builds. Run native and sanitizer suites, focused concurrency tests, affected loopbacks and strict docs. Before release rerun all seven suites on both boards, server debug, ESP-IDF smoke in both modes and supported examples. Include heap failure with exceptions disabled and the single-core C6 debug burst. Check watchdogs and stack margins. Track removed assertions by behavior.

## Implementation and validation

V3 implements all five sections. The [migration guide](../docs/10-getting-started/103-migration.md) covers the public changes. The Client distinction is deliberate. Helpers report whether the operation succeeded. Raw requests deliver a valid exception frame with transport success. Async submission reports acceptance.

### UART finding

On the dual-core S3, the first 8-byte FC06 broadcast at 9600 baud once returned in 280 µs for 8333 µs of wire time. The hardware could look idle before the first byte left the IDF TX ring. Disabling the ring fixed that race but made FIFO refills depend on task scheduling. With a competing task on the single-core C6 at 100 Hz, all six 125-register reads timed out.

The HAL now checks for an empty TX ring before accepting hardware idle. A lower bound on transmission time also guards against IDF versions reporting full free space before the first interrupt. Both checks use one deadline. A 512-byte ring lets the interrupt refill the FIFO under load. On the C6 LP-UART, a 256-byte ring still produced gaps in 3 of 12 loaded transmissions. With 512 bytes, all 48 samples of 255 bytes at 115200 baud had the expected byte count and no frame splits across both UARTs, idle and loaded.

The [RTU loopback](../test/test_rtu_client_loopback/test_main.cpp) checks the first exchange after line changes, short broadcasts and long transmissions at 1200 and 2400 baud on the main UART. The [IDF smoke test](../ci/smoke/main/main.cpp) exercises long FC16 requests and FC03 responses with a competing task.

A separate bench probe timestamped falling edges on the wired peer RX pin. It subtracted 80 bit times from the interval between consecutive broadcast starts. These are sample measurements using GPIO interrupts, subject to ISR latency.

| 8N1 line speed | Minimum gap | S3 observed | C6 observed |
| --- | ---: | ---: | ---: |
| 9600 baud | 4011 µs | 4074–4075 µs | 4052–4073 µs |
| 38400 baud | 1750 µs | 1808 µs | 1791 µs |
| 115200 baud | 1750 µs | 1809 µs | 1791 µs |

For a 255-byte zero payload on the C6 LP-UART, the probe timed the falling edge of software DE relative to the final stop bit. Release followed the stop bit by approximately 232, 76 and 40 µs at 9600, 38400 and 115200 baud respectively. The LP-UART clock rejected the low-speed test configuration, so the 1200 and 2400 runs do not establish LP-UART support at those rates. On S3, the hardware DE probe saw two edges when enabled, none when disabled and two after re-enabling, including changes to baud and line format.

### Checks and footprint

- Host tests passed on macOS and Linux in plain and ASan/UBSan builds, 101 cases each. ThreadSanitizer passed 55 Exchange and 16 Server cases. The [C++17 CI checks](../ci/check_api.py) covered 18 Client buffer combinations and 16 coil list forms. Eight obsolete clamping and NaN runtime cases were retired. Smoke coverage now checks signed and float encodings against the actual register contents.
- Each board passed 194 tests across seven PlatformIO suites, including both Exchange loopbacks, plus six Server tests with debug tracing. In the formatted Server read, the smaller of the two remaining interface stacks was 1148 bytes on S3 and 1336 on C6. With debug stacks and tracing, it was 2512 and 2772 bytes respectively.
- ESP-IDF 5.5.7 on S3 and 6.1 on C6 passed 780 smoke checks each in both normal and debug builds at 100 Hz, including allocation failure with C++ exceptions off and the concurrent burst. No watchdog or stack failures were observed.
- All five PlatformIO examples compiled for S3. All supported ESP-IDF examples compiled on both targets. The standalone dual-HP-UART example requires UART2 and is excluded on C6. Strict MkDocs passed.
- The [PlatformIO object sizes](../docs/40-additional-resources/402-memory-and-system-resources.md) fell by 16 bytes per RTU interface, 40 per TCP interface and 4 per UART HAL. The IDF TX ring costs an additional 256 bytes per installed port compared with the former 256-byte ring. Compared with the preceding Server builds using the same IDF versions, the unchanged Bridge example shrank by 80 bytes on S3 and grew by 160 on C6. The smoke application changed its test workload and is excluded from that comparison.
- Packing directly into the Frame reduced the compiler-reported stack usage of `Client::write<uint16_t>` from 560 to 320 bytes on S3 and 576 to 320 on C6. For `bool` the figures were 560 to 320 and 576 to 304 respectively. These are individual function sizes from the smoke builds with `-Os -fstack-usage`, excluding callees.
