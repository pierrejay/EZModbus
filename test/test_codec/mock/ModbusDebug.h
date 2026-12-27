#pragma once

#ifdef __cplusplus
#include <cstdio>
#include <utility>

// Use the library's real debug API. Only the FreeRTOS output queue is absent.
namespace Modbus {
struct Logger {
    template<class... Args>
    static void logf(const char* fmt, Args&&... args) {
        char line[256];
        (void)std::snprintf(line, sizeof(line), fmt, std::forward<Args>(args)...);
    }
};
}

#include "../../../src/utils/ModbusDebug.hpp"
#endif
