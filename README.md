[![CI](https://github.com/pierrejay/EZModbus/actions/workflows/ci.yml/badge.svg)](https://github.com/pierrejay/EZModbus/actions/workflows/ci.yml)

## Introduction

C++ / FreeRTOS Modbus library for ESP32 with a user-friendly & thread-safe API:

- ESP-IDF & Arduino support
- Modbus RTU (UART/RS-485) & TCP (netif)
- Client, Server & Bridge components, protocol-agnostic and freely composable
- Fixed-size request queues and frame buffers. See [memory requirements](docs/40-additional-resources/402-memory-and-system-resources.md) for heap usage.
- Client: blocking and callback requests, taking turns on a shared RTU or TCP interface
- Server: native multi-register values (e.g. IEEE 754 floats)

## Documentation

[Upgrading EZModbus](docs/10-getting-started/103-migration.md) covers the Client, Server and Bridge changes.

Complete documentation available on [Read the Docs](https://ezmodbus.readthedocs.io/) & in the `/docs` directory.