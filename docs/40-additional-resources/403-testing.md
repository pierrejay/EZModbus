# Testing

Run deterministic checks on the host and transport integration tests on the boards. Both use Unity.

* **Host** — Test the codec, register maps, queue and application logic in normal, debug and ASan/UBSan builds. Tests drive the production queue one operation at a time with explicit tick values. The single-threaded helpers in `test/host.hpp` never block or run tasks.
* **ESP32** — Test the RTU and TCP implementations with FreeRTOS, UART drivers and lwIP. Use these suites for scheduling, contention, actual timeouts, reconnects and stack measurements.

The hardware suites use an ESP32-S3 or ESP32-C6 in loopback mode.

* For Modbus RTU, two physical UART interfaces are used and linked together (RX1 to TX2 and vice-versa)
* For Modbus TCP, we use the internal loopback from LwIP (127.0.0.1) so that both server and client running on the same board can communicate without needing to be connected to an actual LAN or WiFi AP

## Test coverage

Each test category ensures key functionality works as expected:

**Exchange tests**

* `test_exchange` checks admission, fairness, cancellation, slot reuse, reply validation, tick wraparound and Bridge routing through `IInterface`. The host runs without the RTU and TCP tasks.
* `test_exchange_rtu_loopback` checks concurrent Clients, callback teardown, stale replies buffered in the UART and a disconnected TCP writer sharing the RTU bus.
* `test_exchange_tcp_loopback` checks late replies, abandoned writes, disconnects after transmission and revocation of a Bridge write during a downstream reconnect.

**Codec tests:**

* Encoding/decoding for all function codes + frame data conversion
* CRC, MBAP, reg count, error handling
* ~1500 frame tests

**Server tests**

* `test_server` exercises table validation, packed bits, handler order, startup and address filtering on the host.
* `test_rtu_server_loopback` checks two RTU slave IDs, strict and sparse maps, malformed requests, exception replies and recovery.
* `test_server_loopback` shares a map between RTU and TCP. It reads 125 registers and checks stack headroom with a floating-point formatting handler.

**HAL lifecycle**

* `test_hal_lifecycle` checks UART ownership, recovery from an invalid format and RTU attachment. On boards with PSRAM it also checks that startup rejects unsupported task storage. The test uses UART0 and requires a separate USB console.

**RTU client tests** (`test_rtu_client_loopback`)

* Sync & async operations
* Timeout handling, error recovery, interface lifecycle

**TCP tests (client & server)** (`test_tcp_client_loopback`)

* Concurrent RTU and TCP requests to a shared Server and serialization of its handlers
* Framing, connection identity (reused sockets), reconnection, keepalive
* Interface & HAL lifecycle

**Bridge tests** (`test_bridge_loopback`)

* Round-trip operation, gateway exceptions, lifecycle
* Client and Bridge lifetime and response quantity checks
* Server corner cases on dummy interfaces (busy server, Word store), Logger first use

For more details on the testing methodology, see the `test/` directory of the lib.

## Running tests with PlatformIO

The `platformio.ini` file defines host environments (`native`, `native-san`, `native-debug`) and one environment
per hardware board (`s3` and `c6`). Each board environment runs all hardware suites;
use `-f` to select an individual suite.

It requires [pioarduino](https://github.com/pioarduino)'s `espressif32` platform to be installed before running the tests  (except for the host suites `test_codec`, `test_exchange` and `test_server`), and the ESP32 board to be properly wired & connected via USB to the computer.

```bash
# Run codec, Exchange and Server tests on the host
pio test -e native
pio test -e native-san    # AddressSanitizer and UBSan
pio test -e native-debug  # Production formatter with a test log sink

# Run all hardware suites on a wired XIAO ESP32-S3 or ESP32-C6
pio test -e s3
pio test -e c6

# Run one hardware suite on a selected board
pio test -e s3 -f test_rtu_client_loopback
pio test -e c6 -f test_rtu_server_loopback
pio test -e s3 -f test_server_loopback
```

## ESP-IDF checks

GitHub Actions compiles the ESP-IDF examples and builds the smoke test app with and without debug logging
against the checked-out library sources on ESP-IDF v5.4, v5.5 and v6.1 across several chips.
The host job runs the codec, Exchange and Server suites in normal, ASan/UBSan and debug builds.

The smoke test app wires clients, a server and a bridge together on one board (TCP over
127.0.0.1, RTU over two cross-wired UARTs) and checks itself. `ci/smoke.sh` builds, flashes
and runs it for a chosen ESP-IDF version in the official Docker image. See
[ci/README.md](https://github.com/pierrejay/EZModbus/blob/main/ci/README.md) for details.
