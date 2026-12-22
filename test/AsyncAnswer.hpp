#pragma once

// Capture a borrowed callback reply in the test's own buffer. Publishing
// the result last makes the frame visible to the task performing assertions.
struct AsyncAnswer {
    using Result = Modbus::Client::Result;
    std::atomic<Result> result{Modbus::Client::PENDING};
    Modbus::Frame* output = nullptr;

    Result start(Modbus::Client& client, const Modbus::Frame& request, Modbus::Frame& response) {
        output = &response;
        result = Modbus::Client::PENDING;
        return client.sendRequest(request, [](Result status, const Modbus::Frame* reply, void* context) {
            auto& answer = *static_cast<AsyncAnswer*>(context);
            if (reply) *answer.output = *reply;
            answer.result.store(status);
        }, this);
    }

    Result wait() const {
        const auto start = Modbus::TIME_MS();
        while (result == Modbus::Client::PENDING && Modbus::TIME_MS() - start < 2000) vTaskDelay(1);
        return result.load();
    }

    operator Result() const { return result.load(); }
};
