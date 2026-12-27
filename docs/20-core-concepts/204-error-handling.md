# Error handling

Check each call against its own success value. The application and interface classes return `SUCCESS`, UART initialization returns `ESP_OK` and TCP initialization returns `true`. With GCC or Clang, enable `-Werror=unused-result` to catch ignored `[[nodiscard]]` results at build time.

## Client results

For `read()` and `write()`, check for `ERR_EXCEPTION` before handling local or transport failures. The optional exception output contains the device or gateway code only for that result. A failed read leaves the destination untouched.

Raw `sendRequest()` and response callbacks deliver a valid exception frame with `SUCCESS`. Inspect `response.exceptionCode` before using its data. A broadcast write has no acknowledgement from a device.

| Client result | Meaning |
| --- | --- |
| `SUCCESS` | Completed a blocking call, accepted a callback submission, or delivered a valid response to a callback |
| `ERR_EXCEPTION` | Modbus exception from a device or gateway, helpers only |
| `ERR_INVALID_FRAME` | Invalid request or missing callback |
| `ERR_BUSY` | Client occupied, queue full, or blocking call on the interface task |
| `ERR_TX_FAILED` | Connection or transmission failed |
| `ERR_WAIT_TIMEOUT` | Blocking caller stopped waiting |
| `ERR_TIMEOUT` | Interface response deadline expired after TX |
| `ERR_CONNECTION_LOST` | TCP connection lost after TX |
| `ERR_INVALID_RESPONSE` | Inconsistent quantity or write echo |
| `ERR_NOT_INITIALIZED`, `ERR_INIT_FAILED` | Check role and initialization |

## Checking a raw response

`Modbus::Client::PENDING` can mark application state while awaiting a callback. Check the final result before inspecting the response.

```cpp
auto result = client.sendRequest(request, response);
if (result != Modbus::Client::SUCCESS) {
    // Handle error
    Serial.printf("Error: %s\n", Modbus::Client::toString(result));
    return;
}
if (response.exceptionCode != Modbus::NULL_EXCEPTION) {
    Serial.println(Modbus::toString(response.exceptionCode));
    return;
}
```

## Always check & handle return values!

!!! warning
    It's **strongly recommended** to check the return value of every function call, including `begin()` initialization functions. Some errors only become apparent at runtime, and failing to check for these can lead to subtle bugs.

    ```cpp
    // Error check & error message printing at initialization
    auto clientInitRes = client.begin();
    if (clientInitRes != Modbus::Client::SUCCESS) {
        Serial.printf("Failed to initialize Modbus client: %s\n", Modbus::Client::toString(clientInitRes));
        while (true) delay(1000);
    }
    ```
