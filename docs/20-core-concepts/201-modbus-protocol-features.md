# Modbus protocol features

## Slave IDs, Unit IDs and broadcasts

`Frame::slaveId` holds the RTU slave address or the TCP Unit ID. **EZModbus treats a write to ID 0 as a broadcast only on RTU.**

| ID on the wire | RTU Slave ID | TCP Unit ID in EZModbus |
| --- | --- | --- |
| 0 | Broadcast writes only (FC05, FC06, FC15, FC16). No reply. | Reads and writes expect a reply. |
| 1–247 | Individual devices. Reads and writes expect a reply. | Reads and writes expect a reply. |
| 248–255 | Reserved. The Client rejects these IDs and the Server ignores them. | Reads and writes expect a reply. |

**Direct TCP connection.** The IP address selects the server. The [Modbus TCP/IP guide, p. 23](https://www.modbus.org/file/secure/messagingimplementationguide.pdf#page=23) recommends Unit ID 255 (`0xFF`) and explicitly accepts 0. Neither value requests a broadcast. EZModbus accepts the full range 0–255. A particular device may require a specific ID.

**Through a gateway.** The Unit ID can select a device on a downstream bus. [Modbus over Serial Line, §§2.1–2.2](https://www.modbus.org/file/secure/modbusoverserial.pdf#page=7) reserves address 0 for a write to all devices on that bus. Check the gateway’s routing rules before writing to Unit ID 0. The [EZModbus Bridge](../30-how-to-guides/302-modbus-bridge.md#bridge-configuration) rejects TCP → RTU requests at 0 to prevent an unintended broadcast.

## Registers type & Function codes support

### Register types

Both client & server supports all four Modbus register types with appropriate read/write permissions:

* `COIL` (digital outputs, read-write)
* `DISCRETE_INPUT` (digital inputs, read-only)
* `HOLDING_REGISTER` (holding registers, read-write)
* `INPUT_REGISTER` (input registers, read-only)

### Function codes

The function codes supported are the following:

* `READ_COILS` (FC01)
* `READ_DISCRETE_INPUTS` (FC02)
* `READ_HOLDING_REGISTERS`(FC03)
* `READ_INPUT_REGISTERS` (FC04)
* `WRITE_COIL` (FC05)
* `WRITE_REGISTER` (FC06, for holding registers)
* `WRITE_MULTIPLE_COILS` (FC15)
* `WRITE_MULTIPLE_REGISTERS` (FC16, for holding registers)

They are described in the `Modbus::FunctionCode` enum and can be handled by name in user code. Inconsistent frame data triggers explicit codec errors, such as `ERR_INVALID_REG_COUNT` when trying to use a single-write function code while supplying several register values.

!!! note
    Out of simplicity, the function code for “Diagnostics” and “Read/Write multiple registers” have not been implemented, the current features covering most common use cases for interfacing with industrial systems.

## Modbus Role semantics

Since Modbus is a request/response protocol, the `Modbus::Role` defines whether a device is acting as a consumer (the one sending requests) or a provider (the one responding to requests) of Modbus data. Normally, this type is passed as argument when initializing an interface and does not need to be used later on.

Historically, Modbus RTU systems used traditional `MASTER` / `SLAVE` semantics while more recent Modbus TCP devices opted for `CLIENT`/`SERVER` , closest to networking logic. In EZModbus, both work :

* `MASTER` and `CLIENT` are aliases pointing to the same value
* `SLAVE` and `SERVER` as well
