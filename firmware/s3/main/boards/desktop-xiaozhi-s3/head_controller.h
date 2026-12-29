#pragma once
#include <cJSON.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>
#include <atomic>
#include <functional>
#include <string>

// Board-local, bounded worker. Calibration is local USB only, never a model tool.
class HeadController {
public:
    bool Start();
    bool QueueAction(int axis, int amplitude, int repeats, std::string& error);
    void Stop();
    cJSON* StatusJson();
    void SetDiagnostics(std::function<cJSON*()> callback) { diagnostics_ = std::move(callback); }
    void SetBoardCommands(std::function<std::string(const std::string&)> callback) {
        board_command_ = std::move(callback);
    }

private:
    struct Calibration {
        int low = 0, center = 0, high = 0;
        bool Valid() const;
    };
    struct Command {
        enum Kind { Action, Probe, Calibrate, Speed } kind;
        unsigned epoch;
        int axis, amplitude, repeats;
        Calibration calibration;
    };
    struct State {
        Calibration calibration[2];
        int pulse[2] = {0, 0};
        int step_us = 15;
        bool ready = false, busy = false;
        const char* event = "not_started";
    } state_;
    portMUX_TYPE lock_ = portMUX_INITIALIZER_UNLOCKED;
    QueueHandle_t queue_ = nullptr;
    std::atomic_uint epoch_ = 0;
    std::atomic_bool stop_pending_ = false;
    std::function<cJSON*()> diagnostics_;
    std::function<std::string(const std::string&)> board_command_;
    State Snapshot();
    bool Submit(Command command, std::string& error);
    bool Write(int axis, int pulse);
    void Disable();
    bool Move(int axis, int target, unsigned epoch);
    void Run();
    void Console();
    void Parse(const char* line);
};
