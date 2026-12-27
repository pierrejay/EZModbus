[![CI](https://github.com/pierrejay/EZModbus/actions/workflows/ci.yml/badge.svg)](https://github.com/pierrejay/EZModbus/actions/workflows/ci.yml)

## Introduction

C++ / FreeRTOS Modbus library for ESP32 with a user-friendly & thread-safe API:

- ESP-IDF & Arduino support
- Modbus RTU (UART/RS-485) & TCP (netif)
- Client, Server & Bridge components, protocol-agnostic and freely composable
- **100% static allocation by default** for request queues, frame buffers and interface task stacks
- Client: blocking and callback requests, taking turns on a shared RTU or TCP interface
- Server: native multi-register values (e.g. IEEE 754 floats)

At `begin()`, ESP-IDF uses the heap for UART driver resources and one FreeRTOS queue set per TCP interface. ESP-IDF 5.5.7 and 6.1 do not provide `xQueueCreateSetStatic()`. See [memory requirements](https://github.com/pierrejay/EZModbus/blob/v3.0.0-rc3/docs/40-additional-resources/402-memory-and-system-resources.md) for details.

## Documentation

[Upgrading EZModbus](https://github.com/pierrejay/EZModbus/blob/v3.0.0-rc3/docs/10-getting-started/103-migration.md) covers the Client, Server and Bridge changes.

The full documentation is available on [Read the Docs](https://ezmodbus.readthedocs.io/) and in the repository’s `docs/` directory.
