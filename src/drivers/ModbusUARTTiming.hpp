#pragma once

#include <cstdint>
#include <cstddef>

namespace ModbusHAL::timing {

// Modbus RTU uses 3.5 character times below the fixed-gap threshold.
// Round up so that a fractional bit never shortens the required silence.
constexpr uint32_t silenceUs(uint32_t baud) {
    return baud > 19200 ? 1750 : baud ? (38500000u + baud - 1) / baud : 0;
}

// IDF programs a timeout in bits from a whole number of configured symbols.
// Classic ESP32 has 127 units of eight bits, S3/C6 have 1023 bits.
constexpr uint8_t rxSymbols(uint64_t us, uint32_t baud, unsigned bits, unsigned maxBits) {
    const unsigned limit = maxBits / bits;
    if (us > UINT32_MAX) return limit;
    const uint64_t unit = bits * 1000000ULL;
    const uint64_t n = (us * baud + unit - 1) / unit;
    return n > limit ? limit : n ? n : 1;
}

// A bounded extra margin covers tick rounding and scheduling after the last bit.
constexpr uint32_t drainMs(std::size_t bytes, uint32_t baud, unsigned bits) {
    if (!baud) return 0;
    const uint64_t ms = (uint64_t(bytes) * bits * 1000 + baud - 1) / baud;
    return ms > UINT32_MAX - 100 ? UINT32_MAX : ms + 100;
}

} // namespace ModbusHAL::timing
