# EZModbus tests

Run `pio test -e native -e native-san -e native-debug` for the codec, Exchange and Server suites on the host.

Use `pio test -e s3` or `pio test -e c6` for the Arduino hardware suites. See [platformio.ini](../platformio.ini) for board-specific pins. Keep UART0 free for `test_hal_lifecycle` and use the USB console. Cross-connect both bus UARTs, TX to RX in each direction. Select a single suite with `-f test_server_loopback` for a shared RTU and TCP server or `-f test_rtu_server_loopback` for the RTU peer tests.

The [testing guide](../docs/40-additional-resources/403-testing.md) describes the coverage. For the ESP-IDF smoke app see [CI](../ci/README.md).
