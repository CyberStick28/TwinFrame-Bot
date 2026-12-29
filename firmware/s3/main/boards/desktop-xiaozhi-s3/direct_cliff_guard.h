#pragma once
#include <cJSON.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <atomic>
#include <string>
#include "cliff_guard.hpp"
#include "protection_notice.h"
extern "C" {
#include "vl53l0x.h"
}

// The sensor worker alone owns I2C1 and XSHUT. No I2C, NVS, or delays in Filter().
class DirectCliffGuard {
public:
    bool Start();
    bool IsNoticeCurrent(ProtectionNotice notice);
    bool HasSeenLowerDevices() const { return lower_devices_seen_.load(); }
    void SetOwned(bool owned);
    bool Filter(int throttle, int steer, unsigned& pwm_cap, const char** block_reason = nullptr);
    std::string MotionError();
    ProtectionNotice TakeNotice();
    bool QueueCommand(const std::string& command, bool stopped, std::string& error);
    cJSON* StatusJson();

private:
    enum class Action {
        None = 0,
        Front = 1,
        Rear = 2,
        Enable = 3,
        Ack = 5,
        Set = 6,
        TestFault1 = 7,
        TestFault3 = 8
    };
    struct Command {
        Action action = Action::None;
        cliff::Config config{};
        unsigned epoch = 0;
    } pending_;
    struct Saved {
        uint32_t magic;
        cliff::Config config;
    };
    portMUX_TYPE lock_ = portMUX_INITIALIZER_UNLOCKED;
    std::atomic_bool owned_{false};
    std::atomic_bool lower_devices_seen_{false};
    TaskHandle_t task_ = nullptr;
    cliff::Config config_{};
    cliff::State state_{};
    cliff::Sample samples_[2]{};
    cliff::Sample history_[2][8]{};
    unsigned count_[2]{}, next_[2]{};
    unsigned epoch_ = 0;
    bool ready_ = false;
    const char* event_ = "not_started";
    cliff::Reason reason_ = cliff::Reason::Disabled;
    struct MotionBlock {
        const char* reason = "none";
        unsigned count = 0;
        uint64_t time_ms = 0;
        bool detected = false, owned = false, ready = false;
        int pending_action = 0;
        cliff::Sample front{}, rear{};
        cliff::State latches{};
    } last_motion_block_;
    unsigned ack_attempts_ = 0, ack_successes_ = 0;
    uint64_t last_ack_ms_ = 0;
    bool last_ack_ok_ = false;
    esp_err_t error_ = ESP_OK;
    esp_err_t last_fault_error_ = ESP_OK;
    int last_fault_side_ = -1;
    uint64_t last_fault_ms_ = 0;
    unsigned measurement_errors_ = 0, initialization_attempts_ = 0, recoveries_ = 0;
    unsigned inject_failures_ = 0;
    ProtectionNotice notice_ = ProtectionNotice::None;
    unsigned announced_directions_ = 0;
    bool fault_announced_ = false;
    bool fault_latch_ = false;
    i2c_master_bus_handle_t bus_ = nullptr;
    vl53l0x_handle_t sensors_[2]{};
    bool Owns() const;
    bool InitSensors();
    void ReleaseSensors();
    void Run();
    void Sample(unsigned side, bool valid, uint16_t mm);
    void RecordFault(unsigned side, esp_err_t error);
    void ProcessCommand();
    static bool ValidStored(cliff::Config config);
    static uint64_t Now();
};
