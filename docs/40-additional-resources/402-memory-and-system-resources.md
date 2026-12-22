# Memory & system resources

## Memory management

### Zero dynamic allocation by default

EZModbus uses **zero dynamic allocation** in all its component by default. All FreeRTOS objects are created statically (using `xQueueCreateStatic`, `xTaskCreateStatic`, etc.) except for the UART event queue for ESP32 that is created by ESP-IDF (we only use the handle of this queue).

### Strategic memory management in Server

The `Server` component uses a transparent `WordStore` approach for memory management:

* **No hidden allocations**: The server never performs large memory allocations behind the scenes - you explicitly choose your storage strategy
* **Stack or heap flexibility**: Use `StaticWordStore<N>` for stack allocation or `DynamicWordStore` for heap allocation based on your needs
* **Transparent capacity**: Memory requirements are explicit at construction - no surprises about RAM usage during runtime
* **Controlled allocation**: WordStore capacity is user-defined and enforced. Large Word collections (1000s of registers) can be explicitly allocated on heap when needed, with zero reallocation guaranteed

This transparent approach ensures you maintain full control over memory allocation patterns, with no hidden costs or surprise allocations during server operation.

## FreeRTOS resources

### HAL wrappers

* The UART/RS485 HAL wrapper uses the native ESP UART implementation and does not rely on additional tasks.
* The TCP HAL wrapper spins up a task to handle sockets. Its stack size is set to 4096 bytes by default (sufficient for handling 4 sockets at a time i.e. the default max supported), with a priority of `tskIDLE_PRIORITY + 1` & no core affinity. Since the task uses a `select()` loop with a default timeout of 1 second, it spends most of its time doing nothing (idle), and only consumes CPU when awoken by the scheduler to process sockets as reactively as possible.

### Modbus interfaces

Both interfaces rely on a FreeRTOS task to manage communication:

* Modbus RTU interface: 4096 bytes stack size (or 6144 when logs enabled), `tskIDLE_PRIORITY + 1` priority & no core affinity
* Modbus TCP interface: 4096 bytes stack size (or 6144 when logs enabled), `tskIDLE_PRIORITY + 1` priority & no core affinity

Those tasks use an event-driven logic (the TCP one waits on the socket & application queues with `xQueueSet`, the RTU one on the UART event queue alone) and do not consume useless CPU clocks when idle (e.g. continuous polling with `vTaskDelay(1)`).

### Application components

Application classes do not rely on additional tasks to reduce overhead as much as possible:

* Each Bridge owns a fixed array of relays. Each relay holds a single Frame.
* Each Client owns one Exchange and a binary semaphore. Blocking callers sleep on the semaphore. The existing interface task handles transmission, replies, timeouts and callbacks.
* The `Server` is also purely asynchronous, it is fed by the requests forwarded by the transport layer and does not use any FreeRTOS task internally either.

The main execution context that handles Modbus transactions is the task running in the transport layers.

## Flash & RAM footprint

Default object sizes in bytes from PlatformIO loopback builds on ESP32-S3 and ESP32-C6. Interface objects include their task stacks and the request queue. Each Client and Bridge includes its own Exchange storage.

| Object | ESP32-S3 | ESP32-C6 |
| --- | ---: | ---: |
| Client | 408 | 408 |
| Bridge with five relay slots | 1532 | 1532 |
| RTU interface | 5480 | 5480 |
| TCP interface | 6632 | 6628 |
| UART HAL | 168 | 168 |
| TCP HAL | 4844 | 4840 |

The interface queue holds eight pointers, using 32 bytes for the array. Adding a local requester costs one Client. The typed helpers temporarily use a 268-byte Frame on the calling task’s stack. Measure stack margins with the actual application and logging settings.

Add the storage for application Frames, server words, driver and network allocations and any callback contexts separately. Flash use depends on the enabled transports, logging and template instantiations.
