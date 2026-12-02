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
* Both interface are initialized by calling the bridge’s `begin()` method
* The roles determine the direction of request and response forwarding

It relies on the same interface components as you would use for a client or server, so it works entirely in the background without polling or busy-waiting, efficiently utilizing system resources.

## Implementation example

```cpp
// Create instances of your physical interfaces with HAL
ModbusHAL::UART uart(RS485_SERIAL, RS485_BAUD, RS485_CONFIG,
                     RS485_RX_PIN, RS485_TX_PIN, RS485_DE_PIN);
ModbusHAL::TCP  tcpServer(PORT);

// Create interfaces with complementary roles
ModbusInterface::RTU rtuIface(uart, Modbus::CLIENT);  // RTU as master
ModbusInterface::TCP tcpIface(tcpServer, Modbus::SERVER);  // TCP as slave

// Initialize physical interfaces
uart.begin();
tcpServer.begin();

// Create and initialize bridge
Modbus::Bridge bridge(rtuIface, tcpIface);
bridge.begin();

// That's it! All communication now flows automatically
// Your loop() can focus on other application tasks
```

## Bridge configuration

When setting up a Modbus bridge to connect different networks, there are two critical concepts to understand:

* The bridge forwards **one request at a time** to the other side: Modbus is sequential, this is a limitation of the protocol itself, not specific to EZModbus. If several TCP clients use the bridge simultaneously, the requests received meanwhile wait their turn in a queue (`EZMODBUS_BRIDGE_QUEUE_SIZE`, 4 by default), broadcasts included. When the queue is full, they get a `SLAVE_DEVICE_BUSY` exception and can retry later. A broadcast expects no response, so it has no timeout: it ends once sent, and the queue waits meanwhile (e.g. up to 5 s while a TCP client interface reconnects). A client sends one request at a time on its connection: a second one, sent before the first is answered, gets `SLAVE_DEVICE_BUSY`. In RTU mode this should not happen since a multi-master topology is forbidden as per the Modbus specification (and not recommended anyway due to the RS485 half-duplex nature).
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

* `GATEWAY_TARGET_DEVICE_FAILED_TO_RESPOND` (0x0B) if the device doesn't answer within the bridge timeout (1 second by default), or answers a read with another quantity of values than requested
* `GATEWAY_PATH_UNAVAILABLE` (0x0A) if the request can't be forwarded at all (e.g. Unit ID above 247 towards RTU)

The timeout can be set when creating the bridge (or globally with `EZMODBUS_BRIDGE_TIMEOUT_MS`). It must stay below the TCP transaction safety timeout (`EZMODBUS_TCP_TXN_SAFETY_TIMEOUT`, 5 s by default), otherwise `begin()` fails:

```cpp
Modbus::Bridge bridge(rtuIface, tcpIface, 500); // 500 ms timeout
```

!!! note
    Keep the bridge timeout above the response time of the slowest device, and below the timeout of the clients connecting to the bridge. Their timeout must also cover the time their request waits in the queue, behind the requests of the other clients. A request still unanswered when the TCP safety timeout expires gets no answer. Over RTU, the protocol has no transaction ID: a response is matched to the pending request by slave ID & function code only. A response arriving after its timeout is dropped if no request is pending, but taken as the answer to a pending request to the same device & function code.

!!! note
    Like any application, destroy the bridge before its interfaces (see [Creating & destroying objects at runtime](../20-core-concepts/200-library-overview.md#creating-destroying-objects-at-runtime)).
