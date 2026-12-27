# Welcome

## Welcome to the EZModbus documentation !

EZModbus is a **C++ Modbus RTU/TCP library based on FreeRTOS**, designed for ESP32 projects on Arduino & ESP-IDF.

It aims to offers a refreshing alternative to other Modbus implementations by prioritizing user experience, flexibility and efficiency, with a fully asynchronous & event-driven approach.

This documentation covers most aspects of the library from installation to advanced usage, with practical examples and API reference.

Already using EZModbus? See the [upgrade guide](10-getting-started/103-migration.md).

## Key features

- Compatible with both ESP-IDF & Arduino frameworks
- Support for Modbus RTU (UART/RS-485) & Modbus TCP (WiFi/Ethernet/netif)
- Client, Server & Bridge components included, compatible with both protocols
- Easy coupling of components to suit any Modbus application needs
- Multiple Clients can share an interface. Server handlers run serially on the interface tasks.
- **100% static allocation by default** for request queues, frame buffers and interface task stacks
- Server allows safe advertising of data encoded on several registers (e.g. IEEE 754 floats)
- Comprehensive Unity test suite running on real hardware

At `begin()`, ESP-IDF uses the heap for UART driver resources and one FreeRTOS queue set per TCP interface. ESP-IDF 5.5.7 and 6.1 do not provide `xQueueCreateSetStatic()`. See [memory requirements](40-additional-resources/402-memory-and-system-resources.md) for details.

## GitHub repository

Repository URL : [https://github.com/pierrejay/EZModbus/](https://github.com/pierrejay/EZModbus/)

