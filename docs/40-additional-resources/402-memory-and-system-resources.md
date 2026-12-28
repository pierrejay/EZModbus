# Memory & system resources

## Memory management

### Static storage and driver allocations

Keep the RTU interface, TCP interface and TCP HAL in internal RAM. Each contains a FreeRTOS task control block. On boards where `new` can return PSRAM, prefer global or static objects in internal RAM. Startup fails cleanly if FreeRTOS cannot use the embedded task storage.

The RTU and TCP interfaces store their task stacks, request queues and synchronization objects inline. The object sizes below exclude these startup allocations on the heap.

- Each TCP interface calls `xQueueCreateSet()` once at `begin()` to wait for socket and application events. The FreeRTOS versions in ESP-IDF 5.5.7 and 6.1 provide no `xQueueCreateSetStatic()`. All requests share that queue set. The network stack also needs memory for sockets and buffers.
- ESP-IDF allocates a 512-byte RX ring, a 512-byte TX ring, an event queue and driver bookkeeping for each UART at `begin()`.

UART startup also uses one shared static mutex (96 bytes on both boards).

The optional Logger allocates its queue and task on the heap. Allow for 16 messages of up to 256 bytes each and a 4096-byte stack by default, plus FreeRTOS overhead.

### Server memory

A Word occupies 16 bytes on ESP32. A fixed `constexpr` table can live in flash. The Server borrows the array without copying it. The application still owns the cells and handler contexts.

For a map built during startup, `WordStore<N>` holds N entries inside the object. `WordStore store(n);` allocates n entries once on the heap. Neither grows after construction.

Each interface builds its own reply on its task stack. Register handlers work directly on frame data. Bit handlers use a temporary buffer of up to 16 elements. Measure the stack high-water mark with your own handlers, particularly if they format floats or log messages. Override the [task stack sizes](401-settings-compile-flags.md) if needed.

In the shared RTU/TCP suite on 2026-12-27, a 125-register read and a separate floating-point formatting handler produced the following minimum free stack sizes. These are high-water marks for the entire server-side task during one run per configuration. Interrupts, handlers and traffic can change the result. Earlier runs with the same 4096-byte RTU stack on the S3 recorded as little as 960 bytes free.

| Board | Debug | RTU / TCP stack | RTU free | TCP free |
| --- | --- | ---: | ---: | ---: |
| XIAO ESP32-S3 | off | 4096 / 4096 B | 1132 B | 1156 B |
| XIAO ESP32-S3 | on | 6144 / 6144 B | 2540 B | 2408 B |
| ESP32-C6 | off | 4096 / 4096 B | 1388 B | 1352 B |
| ESP32-C6 | on | 6144 / 6144 B | 2732 B | 2808 B |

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
| Server excluding map and application data | 148 | 148 |
| Bridge with five relay slots | 1532 | 1532 |
| RTU interface | 5464 | 5464 |
| TCP interface | 6596 | 6592 |
| UART HAL | 168 | 168 |
| TCP HAL | 4848 | 4844 |

The interface queue holds eight pointers, using 32 bytes for the array. Adding a local requester costs one Client. The typed helpers temporarily use a 268-byte Frame on the calling task’s stack. Writes pack directly into that Frame. Measure stack margins with the actual application and logging settings.

Add the storage for application Frames, server words, driver and network allocations and any callback contexts separately. Flash use depends on the enabled transports, logging and template instantiations.
