# Modbus Bridge

The Modbus Bridge is a powerful component that transparently connects two different Modbus interfaces, allowing seamless communication between networks or protocols. This is ideal for integrating legacy RTU devices with modern TCP networks, or creating protocol converters for industrial environments.

## Core functionality

The Bridge acts as a bidirectional proxy between two interfaces:

* It forwards requests from a slave interface to a master interface
* It returns responses from the master interface back to the slave
* It preserves the original message content while converting the protocol format
* No programming logic is required beyond setup - forwarding happens automatically

## Interface requirements

The Bridge requires interfaces with complementary roles:

* One interface must be configured as `CLIENT`/`MASTER`
* The other interface must be configured as `SERVER`/`SLAVE`
* Call `bridge.begin()` to initialize both interfaces
* The roles determine the direction of request and response forwarding

The Bridge reserves the responder before starting either interface. An existing TCP responder or a busy callback registry prevents startup. If initialization fails, the Bridge releases its reservation. Interfaces that already started keep running. Retry `begin()` from the application task once the conflict is resolved.

During startup the Bridge can return `SLAVE_DEVICE_BUSY` for routable unicast requests. It ignores broadcasts until ready.

## Implementation example

```cpp
// Create instances of your physical interfaces with HAL
ModbusHAL::UART uart(RS485_SERIAL, RS485_BAUD, RS485_CONFIG,
                     RS485_RX_PIN, RS485_TX_PIN, RS485_DE_PIN);
ModbusHAL::TCP  tcpServer(PORT);

// Create interfaces with complementary roles
ModbusInterface::RTU rtuIface(uart, Modbus::CLIENT);  // RTU as master
ModbusInterface::TCP tcpIface(tcpServer, Modbus::SERVER);  // TCP as slave

Modbus::Bridge bridge(rtuIface, tcpIface);

bool startBridge() {
    return uart.begin() == ESP_OK && tcpServer.begin() &&
           bridge.begin() == Modbus::Bridge::SUCCESS;
}
```

## Bridge configuration

!!! warning "Use the Bridge as the only responder on its RTU server segment"
    The Bridge listens to every valid slave address. Another slave’s FC05 or FC06 reply echoes the request, so the Bridge can forward the same write twice. On the RTU master side, the Bridge can talk to multiple slaves.

The Bridge forwards IDs 1–247 unchanged. IDs 248–255 pass through a TCP → TCP Bridge. For TCP → RTU they return `GATEWAY_PATH_UNAVAILABLE` (0x0A) without serial transmission. An RTU input ignores them. [ID 0](300-modbus-client-master.md#handling-broadcast-requests) depends on both transports.

| Incoming → outgoing | Address or Unit ID 0 |
| --- | --- |
| TCP → RTU | Return `GATEWAY_PATH_UNAVAILABLE` (0x0A) for a read or write. Nothing reaches the serial bus. |
| TCP → TCP | Forward the request and relay the response, including any exception. |
| RTU → TCP | Ignore the broadcast. No TCP request or RTU reply. |
| RTU → RTU | Forward the broadcast write to the other bus without replying. |

An RTU broadcast can affect every device on both serial segments. See [Modbus over Serial Line, §2.1](https://www.modbus.org/file/secure/modbusoverseriallegacy.pdf#page=7). Blocking the TCP to RTU conversion is an EZModbus routing policy.

* Each admitted request borrows a relay and joins the same queue as local Clients. The Bridge yields to other requesters after each turn. The default pool holds five relays. A full pool or queue returns `SLAVE_DEVICE_BUSY` for addressed requests. Each TCP connection can have one open request.
* When configuring the bridge, you must think from the perspective of your connection **relative to the host (microcontroller running EZModbus)**, not from the perspective of the device itself:
    * If you’re connecting to a Modbus slave device (like a sensor or actuator), that segment of your bridge must be configured as `MASTER`/`CLIENT`
    * If you’re connecting to a Modbus master device (like a PLC/SCADA system), that segment of your bridge must be configured as `SLAVE`/`SERVER`

This often creates confusion because you need to configure the interface with the **opposite role** of the device you’re connecting to:

```cpp
// CORRECT CONFIGURATION:
// Connecting to a SLAVE device over RTU, and exposing it to TCP masters
// 1. RTU as CLIENT to talk to a SLAVE
ModbusInterface::RTU rtuIface(uart, Modbus::CLIENT);  
// 2. TCP as SERVER to accept connection from CLIENTS
ModbusInterface::TCP tcpIface(tcpServer, Modbus::SERVER);  

// INCORRECT (wouldn't work):
// ModbusInterface::RTU rtuIface(uart, Modbus::SERVER);
```

## Timeout management

The Bridge answers on behalf of the device behind it when that device can't, as a Modbus gateway should:

* `GATEWAY_TARGET_DEVICE_FAILED_TO_RESPOND` (0x0B) if the device misses the downstream interface’s response deadline (1 second after transmission by default), returns an inconsistent read quantity or write echo, or the downstream TCP connection drops after transmission
* `GATEWAY_PATH_UNAVAILABLE` (0x0A) if the request can't be forwarded at all (e.g. Unit ID above 247 towards RTU)

Set the response deadline on the downstream interface.

```cpp
ModbusInterface::RTU rtuIface(uart, Modbus::MASTER, 500);
ModbusInterface::TCP tcpIface(tcpServer, Modbus::SERVER);
Modbus::Bridge bridge(tcpIface, rtuIface);
Modbus::Client local(rtuIface, 1000);
```

The TCP server safety timeout includes time in the queue and connection setup. One downstream TCP reconnect can take 5 seconds, the entire default safety interval. An expired upstream transaction can therefore receive no gateway exception. Configure the upstream budget to cover expected queueing, connection setup and the device response.

When the Bridge detects an upstream TCP disconnect or transaction expiry, it revokes any queued request for that transaction. The interface checks again after a downstream TCP reconnect. Once committed, a write may execute even if the upstream peer has gone away. RTU has no disconnect signal or transaction ID. Allow enough time for the complete operation before issuing another request.

Destroy the Bridge on an application task before either interface. If the Bridge is destroyed with a request pending, or the TCP server receives a request without a responder, that request can remain unanswered. Further requests on the same connection receive `SLAVE_DEVICE_BUSY` until the transaction expires (five seconds by default).
