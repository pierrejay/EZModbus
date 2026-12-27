# Quick Start Guide

This quick start guide presents the basic usage of EZModbus for `Client`, `Server` & `Bridge` applications, with the Arduino API.

For ESP-IDF, use the [IDF UART configuration](../20-core-concepts/205-hal-wrappers.md#esp-idf) and the ESP-IDF examples.

## Modbus Client

This example shows how to read a single holding register over Modbus RTU using the simple helper method. Detailed use of sync/async requests and Frame-based API is introduced in the [How To Guides > Modbus Client (Master)](../30-how-to-guides/300-modbus-client-master.md) section of this guide.

```cpp
#include <Arduino.h>
#include <EZModbus.h>

// Target device and register
#define SLAVE_ID       1
#define REG_ADDRESS    100  // Holding register 100

// Define UART config
ModbusHAL::UART::Config uartConfig = {
    .serial = Serial2,
    .baud = 9600,
    .config = SERIAL_8N1,
    .rxPin = 15,
    .txPin = 14,
    .dePin = 5
};

// Instantiate UART, interface and client
ModbusHAL::UART         uart(uartConfig);
ModbusInterface::RTU    rtu(uart, Modbus::CLIENT);
Modbus::Client          client(rtu);

void setup() {
  Serial.begin(115200);  // Debug serial

  // Initialize UART + Modbus Client
  if (uart.begin() != ESP_OK || client.begin() != Modbus::Client::SUCCESS) {
    Serial.println("Client startup failed");
    while (true) delay(1000);
  }

  Serial.println("✅ Modbus RTU client ready");
}

void loop() {
  uint16_t value;
  Modbus::ExceptionCode excep;

  // Read one holding register synchronously (waits until response or timeout)
  auto result = client.read(SLAVE_ID, Modbus::HOLDING_REGISTER, REG_ADDRESS, 1, &value, &excep);

  if (result == Modbus::Client::ERR_EXCEPTION) {
    Serial.printf("Modbus exception: %s\n", Modbus::toString(excep));
  } else if (result != Modbus::Client::SUCCESS) {
    Serial.println(Modbus::Client::toString(result));
  } else {
    Serial.printf("Register %d value: %d\n", REG_ADDRESS, value);
  }

  delay(1000);
}
```

That's it! Your ESP32 now reads a register every second.

## Modbus Server

Expose a writable coil and two read-only sensors. The table stays fixed while the application updates the values. See [handler functions](../30-how-to-guides/301-modbus-server-slave.md#handler-functions) for validation and multi-register values.

```cpp
#include <Arduino.h>
#include <EZModbus.h>

// Our server slave ID
#define SERVER_SLAVEID      1

// Define UART config
ModbusHAL::UART::Config uartConfig = {
    .serial = Serial2,
    .baud = 9600,
    .config = SERIAL_8N1,
    .rxPin = 15,     
    .txPin = 14,
    .dePin = 5
};

ModbusHAL::UART uart(uartConfig);
ModbusInterface::RTU rtu(uart, Modbus::SERVER);

std::atomic<bool> fanState{false};
std::atomic<uint16_t> temperature{230}, humidity{450};
static constexpr Modbus::Word words[] = {
    {Modbus::COIL, 1, fanState},
    {Modbus::INPUT_REGISTER, 100, temperature},
    {Modbus::INPUT_REGISTER, 101, humidity},
};
static_assert(Modbus::isValidWordTable(words));
Modbus::Server server(rtu, words, SERVER_SLAVEID);

void setup() {
  Serial.begin(115200);
  if (uart.begin() != ESP_OK || server.begin() != Modbus::Server::SUCCESS) {
    Serial.println("Server startup failed");
    while (true) delay(1000);
  }
}

void loop() {
  // Update sensor values (in a real application, read from actual sensors)
  temperature = 230 + random(-10, 10);
  humidity = 450 + random(-20, 20);
  delay(1000); // Loop every second
}
```

No need to poll the server, it will process automatically incoming requests and fetch/update values in the background.

## Modbus Bridge

```cpp
#include <Arduino.h>
#include <EZModbus.h>
#include <WiFi.h>

// WiFi settings
const char* ssid = "YourNetworkName";
const char* password = "YourPassword";

// Define UART config
ModbusHAL::UART::Config uartConfig = {
    .serial = Serial2,
    .baud = 9600,
    .config = SERIAL_8N1,
    .rxPin = 15,     
    .txPin = 14,
    .dePin = 5
};

// Create TCP server on port 502 (standard Modbus TCP port) 
// & setup UART port with RS485 config
ModbusHAL::TCP  tcpServer(502);
ModbusHAL::UART uart(uartConfig);

// Create interfaces with complementary roles
ModbusInterface::RTU rtu(uart, Modbus::CLIENT);
ModbusInterface::TCP tcp(tcpServer, Modbus::SERVER);

// Create bridge to connect the interfaces
Modbus::Bridge bridge(rtu, tcp);

void setup() {
  Serial.begin(115200);
  Serial.println("Starting Modbus Bridge...");
  
  // Connect to WiFi
  WiFi.begin(ssid, password);
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }
  Serial.println();
  Serial.print("Connected to WiFi. IP address: ");
  Serial.println(WiFi.localIP());
  
  if (!tcpServer.begin() || uart.begin() != ESP_OK ||
      bridge.begin() != Modbus::Bridge::SUCCESS) {
    Serial.println("Bridge startup failed");
    while (true) delay(1000);
  }

  Serial.println("Modbus bridge initialized!");
}

void loop() {
  // The bridge handles everything automatically in the background
  // If you just want to let it run, you can safely delete the main task
	vTaskDelete(NULL);
}
```

TCP requests for Unit IDs 1–247 go to the RTU bus. The Bridge returns the corresponding replies to TCP. [Unit ID 0 is rejected](../30-how-to-guides/302-modbus-bridge.md#bridge-configuration) to prevent a serial broadcast.
