# Coupling Modbus components

## Connecting multiple components to a single interface

EZModbus’s modular design allows you to connect multiple application components to the same physical interface, offering flexible configurations for complex scenarios.

### Server: multiple servers on one interface

Use distinct slave IDs on a shared RTU interface. Each Server can have a different map.

```cpp
// rtuIface is an RTU slave interface. Initialize the UART first.
static std::atomic<uint16_t> temperature{220}, humidity{450};
static constexpr Modbus::Word tempMap[] = {{Modbus::INPUT_REGISTER, 0, temperature}};
static constexpr Modbus::Word humMap[] = {{Modbus::INPUT_REGISTER, 0, humidity}};
Modbus::Server temperatureServer(rtuIface, tempMap, 1);
Modbus::Server humidityServer(rtuIface, humMap, 2);

bool startServers() {
    return temperatureServer.begin() == Modbus::Server::SUCCESS &&
           humidityServer.begin() == Modbus::Server::SUCCESS;
}
```

A TCP server interface accepts all Unit IDs. Only one Server or Bridge can register as its responder. Further attempts fail until that responder is destroyed. Passive observers can still use `setRcvCallback()`. Use separate ports for multiple independent TCP servers.

### Server: single server shared by multiple interfaces

A single server instance can accept multiple interfaces simultaneously, allowing the same register map to be accessible through different protocols:

```cpp
// Use one table on both interfaces, after initializing both HALs.
Modbus::Server server({&tcpIface, &rtuIface}, tempMap, 1);
bool startSharedServer() { return server.begin() == Modbus::Server::SUCCESS; }
```

By design, the server accepts any set of interfaces of any type (RTU/TCP mix) up to `MAX_INTERFACES` limit (2 by default). The server handles interface initialization and ensures thread-safe concurrent access through an internal mutex.

See [Modbus Server (Slave)](301-modbus-server-slave.md#multi-interface-setup) for detailed configuration and usage.

### Client: Multiple clients on one interface

Several local Clients can share a single RTU or TCP master.

```cpp
// Create one UART & RTU interface
ModbusHAL::UART uart(uartConfig);
ModbusInterface::RTU rtuIface(uart, Modbus::MASTER);

// Create multiple clients
Modbus::Client temperatureClient(rtuIface);
Modbus::Client controlClient(rtuIface);

bool startClients() {
    return uart.begin() == ESP_OK &&
           temperatureClient.begin() == Modbus::Client::SUCCESS &&
           controlClient.begin() == Modbus::Client::SUCCESS;
}
```

!!! note
    RTU and TCP both serialize transactions. Requesters take turns, one request each, in order of arrival. Each Client can have one pending request. Different Clients can submit concurrently. A full queue or occupied Client returns `ERR_BUSY`.

### Bridge: multiple Bridges & combination of Bridge and Client/Server

**✅  Possible: combination of Bridge and Client/Server**

A Client and a Bridge can share an initiating RTU or TCP interface. Both submit to its queue and take turns. The Bridge counts as one requester, whatever the number of upstream connections. Each response reaches its own requester. Keep one owner for each server-side request so only one application answers it.

## Using multiple physical interfaces

If you need to communicate with separate Modbus networks from the same MCU, simply create multiple interface instances for each physical connection:

```cpp
// Provide a different UART configuration for each port.
ModbusHAL::UART uart1(firstConfig), uart2(secondConfig);

// Create RTU interfaces
ModbusInterface::RTU rtuIface1(uart1, Modbus::CLIENT);
ModbusInterface::RTU rtuIface2(uart2, Modbus::SERVER); 

// Create Modbus Client & Server instances
Modbus::Client client(rtuIface1);
static std::atomic<uint16_t> value{0};
static constexpr Modbus::Word words[] = {{Modbus::HOLDING_REGISTER, 1, value}};
Modbus::Server server(rtuIface2, words, 1);

bool startBoth() {
    return uart1.begin() == ESP_OK && uart2.begin() == ESP_OK &&
           client.begin() == Modbus::Client::SUCCESS &&
           server.begin() == Modbus::Server::SUCCESS;
}
```

This approach gives you complete flexibility to connect your ESP32 to multiple Modbus networks simultaneously, with each interface operating independently.
