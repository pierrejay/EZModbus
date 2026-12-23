# Modbus::Word

A **Word** is the smallest block a client can access in a server map. It belongs to one register type and starts at a Modbus address. For example, a 32-bit float occupies two 16-bit registers. A request for either half alone returns `ILLEGAL_DATA_ADDRESS`.

![Mapping registers to Words](../99-assets/word_concept.png)

| Data | Declaration | Maximum width |
| --- | --- | --- |
| Single register | `{type, address, atomicUint16}` | 1 |
| Coil or discrete input | `{type, address, atomicBool}` | 1 |
| Read-only register block | `{type, address, width, read}` | 125 registers |
| Writable register block | `{type, address, width, read, write}` | 123 registers |
| Coil or discrete input block | Handlers receive one 0 or 1 per bit | 16 bits |

The map fixes the layout at startup. Values can change during operation. A request may cover several complete Words. The Server validates the range and permissions before calling any handlers. If a later handler declines a write, earlier changes remain in effect.

See the [Server guide](../30-how-to-guides/301-modbus-server-slave.md) for declarations, request metadata and examples.
