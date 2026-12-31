# Logging/debugging

Debug traces show transport errors, frame contents, round-trip times and file locations. For example, a holding register read starts with the following fields.

```text
> Type           : request
> Function code  : 0x03 (read holding registers)
> Slave ID       : 1
> Register Addr  : 9999
> Register Count : 1
```

With tracing disabled, the inline logging functions do nothing. C++ still evaluates their arguments. Avoid side effects and guard expensive diagnostic work with `#ifdef EZMODBUS_DEBUG`.

## Enable debug logging

To enable debug, add the `EZMODBUS_DEBUG` compile flag. Refer to the section [Settings (compile flags)](../40-additional-resources/401-settings-compile-flags.md) for PlatformIO & IDF guidelines.

## Queue behavior

The logger queues up to 16 messages by default (`EZMODBUS_LOG_Q_SIZE`). When the queue is full, it drops new messages so that Modbus tasks can keep running. A gap in a debug trace does not necessarily mean a frame was lost.

When the FreeRTOS tick is longer than 5 ms (for example, 10 ms at 100 Hz), the logger writes up to four queued messages and then waits one tick. This gives the idle task time to run even during sustained debug output.

## Default outputs & settings

- **Arduino/PlatformIO:** logs go to `Serial` by default (i.e. USB CDC on most ESP32 boards). You can redirect to another `HardwareSerial` with `EZMODBUS_LOG_OUTPUT`.

- **ESP-IDF:** logs go to the IDF console (`printf` to stdout). The console destination is configured in menuconfig: `ESP System Settings → Channel for console output` (USB CDC/JTAG or UART).

On both frameworks, the interface task handles response timeouts and runs request callbacks. Check its remaining stack with debug traces enabled.

Other debug settings are explained in the [Settings (compile flags)](../40-additional-resources/401-settings-compile-flags.md) section.