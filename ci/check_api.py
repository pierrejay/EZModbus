"""Compile valid and invalid V3 calls against the host Exchange headers."""

import os
from pathlib import Path
import subprocess

ROOT = Path(__file__).resolve().parents[1]
COMMAND = [
    os.environ.get("CXX", "c++"), "-std=c++17", "-Werror=narrowing", "-Werror=unused-result",
    "-DNATIVE_TEST", "-include", "test/test_codec/mock/ModbusDebug.h",
    "-Itest/test_exchange/mock", "-Isrc", "-fsyntax-only", "-x", "c++", "-",
]


def check(statement, diagnostic=None):
    source = f"""
#include "test/test_exchange/host.hpp"
#include "apps/ModbusClient.h"
using namespace Modbus;
void probe(Client& client) {{ {statement} }}
"""
    result = subprocess.run(COMMAND, input=source, cwd=ROOT, text=True, capture_output=True)
    if diagnostic is None:
        if result.returncode == 0:
            return
    elif result.returncode > 0 and diagnostic in result.stderr:
        return
    expected = f"rejection with {diagnostic!r}" if diagnostic else "successful compilation"
    raise SystemExit(f"{statement}\nExpected {expected}\n{result.stderr}")


if __name__ == "__main__":
    for call in ("client.begin()", "client.sendRequest(f, f)", "f.setUint16(1, 0)"):
        check(f"Frame f; (void){call};")
        check(f"Frame f; {call};", "nodiscard")
    print("Ignored result checks passed")

    check("ExchangeQueue q(1); q.transmitted(true, 0, true);")
    check("ExchangeQueue q(1); q.transmitted(true, 0);", "transmitted")
    print("Explicit transport addressing check passed")

    for method in ("read", "write"):
        for unit in ("true", "COIL"):
            check(f"uint16_t x{{}}; (void)client.{method}({unit}, COIL, 1, 1, &x);", "Pass a numeric unit ID")
        for t in ("uint16_t", "bool", "int8_t", "uint8_t", "int16_t", "int32_t", "uint32_t", "float", "double"):
            error = None if t in ("uint16_t", "bool") else f"Client::{method} requires"
            check(f"{t} x{{}}; (void)client.{method}(1, COIL, 1, 1, &x);", error)
    print("Client buffer checks passed")

    for method in ("Frame{}.setCoils", "packCoils"):
        for values in ("true, false", "1, 0", "1", "", "x != 0"):
            check(f"uint16_t x = 3; (void){method}({{{values}}});")
        for values in ("2, 0", "-1, 0", "x"):
            check(f"uint16_t x = 3; (void){method}({{{values}}});", "narrow")
    print("Coil list checks passed")
