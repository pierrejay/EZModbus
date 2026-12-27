# Installation

## Dependencies

### Hardware

EZModbus supports single-core and dual-core ESP32 chips.

* **Modbus RTU over RS-485** uses a UART and an RS-485 transceiver. Connect RXD and TXD. If the transceiver needs a driver enable (DE) signal, connect DE to a GPIO.
* **Modbus TCP** uses the ESP32 TCP/IP stack. Initialize your Wi-Fi or Ethernet interface before creating the TCP instance.

### Environment

* ESP-IDF v5.4+ (CI-tested on v5.4, v5.5 and v6.1 - see [Testing](../40-additional-resources/403-testing.md))
* or ESP32 Arduino Core (tested on v3.0+) & PlatformIO - see [pioarduino](https://github.com/pioarduino/platform-espressif32/tree/55.03.39)
* Requires C++17 or up (normally already enabled in ESP-IDF & PlatformIO)

## Installation

### Component Manager installation

* Add the dependency to your project's `idf_component.yml`:

    ```yaml
    dependencies:
      pierrejay/ezmodbus: "^3.0.0"
    ```

* Build your project - the component will be downloaded automatically:

    ```bash
    idf.py build
    ```

* Include in your code:

    ```cpp
    #include "EZModbus.h"
    ```

### Manual installation (alternative)

* Clone the repo into the `components` folder in your project - **its name should be in lowercase to match the ESP-IDF component naming**:

    ```bash
    cd /path/to/your/project/components
    git clone https://github.com/pierrejay/EZModbus.git ezmodbus
    ```

* Declare the dependency in your application's component `CMakeLists.txt` (normally `main/CMakeLists.txt`):

    ```cmake
    idf_component_register(SRCS "main.cpp"
                           INCLUDE_DIRS "."
                           PRIV_REQUIRES ezmodbus)
    ```

* Include in your code:

    ```cpp
    #include "EZModbus.h"
    ```

### PlatformIO Installation

* Clone the repo into your `lib` folder
* In your main sketch, include:

```cpp
#include <EZModbus.h>
```
