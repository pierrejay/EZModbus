[![CI](https://github.com/pierrejay/EZModbus/actions/workflows/ci.yml/badge.svg)](https://github.com/pierrejay/EZModbus/actions/workflows/ci.yml)

## Introduction

C++ / FreeRTOS Modbus library for ESP32 with a user-friendly & thread-safe API:

- ESP-IDF & Arduino support
- Modbus RTU (UART/RS-485) & TCP (netif)
- Client, Server & Bridge components, protocol-agnostic and freely composable
- 100% static allocation by default (except QueueSet at init & IDF-managed driver resources)
- Client: blocking and callback requests, taking turns on a shared RTU or TCP interface
- Server: native multi-register values (e.g. IEEE 754 floats)

## Documentation

[Upgrading EZModbus](https://github.com/pierrejay/EZModbus/blob/v3.0.0-rc3/docs/10-getting-started/103-migration.md) covers the Client, Server and Bridge changes.

The full documentation is available on [Read the Docs](https://ezmodbus.readthedocs.io/) and in the repository’s `docs/` directory.
