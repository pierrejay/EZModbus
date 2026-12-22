# EZModbus ESP-IDF smoke test (see ci/README.md)
cmake_minimum_required(VERSION 3.16)

# Exercise the same FreeRTOS stack defaults with and without library logging.
if(EZMODBUS_DEBUG)
    add_compile_definitions(EZMODBUS_DEBUG)
    set(SDKCONFIG "${CMAKE_BINARY_DIR}/sdkconfig")
endif()

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(ezmodbus_smoke)
