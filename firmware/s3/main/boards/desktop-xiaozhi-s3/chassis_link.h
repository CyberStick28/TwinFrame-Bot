#pragma once
#include <cJSON.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <cstdint>
#include <functional>
#include <string>
#include "direct_cliff_guard.h"
#include "direct_motor.h"
#include "guard_link.h"
#include "transport_selector.h"
extern "C" {
#include "link_protocol.h"
}

// Board-local transport. Never takes over the phone's mode and never blocks audio callbacks.
class ChassisLink {
public:
    static constexpr int kMaxStraightDurationMs = 10000;
    static constexpr int kMaxTurnDurationMs = 2000;
    bool Start();
    void SetNetworkAvailable(bool available);
    bool QueueMotion(int throttle, int steer, int duration_ms, std::string& error);
    bool QueueGpioProbe(int pin, std::string& error);
    bool QueueGpioPair(bool forward, std::string& error);
    bool Stop(std::string& error);
    bool EmergencyStop(std::string& error);
    bool Resume(std::string& error);
    cJSON* StatusJson();
    bool QueueMotorRecoveryTest(std::string& error);
    bool QueueOwnershipTest(std::string& error);
    bool QueueGuardCommand(const std::string& command, std::string& error);
    // Configure once before Start(); worker callbacks must be nonblocking.
    void SetProtectionNotifier(std::function<void(ProtectionNotice)> notifier) {
        protection_notifier_ = std::move(notifier);
    }
    void SetProtectionDiagnostics(std::function<uint32_t()> diagnostics) {
        protection_diagnostics_ = std::move(diagnostics);
    }
    bool IsDirect() { return Snapshot().transport == ChassisTransport::Direct; }
    bool HasProtectionVoice();
    bool IsProtectionNoticeCurrent(ProtectionNotice notice);

private:
    struct State {
        bool online = false;
        bool network = false;
        uint8_t mode = 0;
        uint8_t flags = 0;
        int8_t left = 0, right = 0;
        int64_t ack_time = 0;
        int throttle = 0, steer = 0;
        int64_t deadline = 0;
        unsigned intent = 0;
        int probe_pin = -1;
        int probe_pair = 0;
        bool stop_pending = false;
        bool resume_pending = false;
        bool guard_ack_pending = false, guard_ack_waiting = false, guard_event_seen = false;
        int64_t guard_time = 0, guard_ack_deadline = 0;
        guard_link_snapshot_t c3_guard{};
        ChassisTransport transport = ChassisTransport::Waiting;
        bool direct_ready = false;
        bool motor_recovery_test = false;
        bool ownership_test = false;
        unsigned motor_recoveries = 0;
        const char* direct_failure = "none";
        unsigned direct_boost_pad_bits = 0;
        int64_t direct_boost_sample_us = 0;
        const char* event = "idle";
    } state_;
    portMUX_TYPE lock_ = portMUX_INITIALIZER_UNLOCKED;
    TaskHandle_t task_ = nullptr;
    uint32_t session_ = 0;
    uint16_t sequence_ = 0, acknowledged_ = 0;
    bool have_ack_ = false;
    DirectMotor direct_;
    DirectCliffGuard guard_;
    std::function<void(ProtectionNotice)> protection_notifier_;
    std::function<uint32_t()> protection_diagnostics_;
    TransportSelector selector_;
    int64_t direct_retry_safe_since_ = 0;
    int64_t direct_retry_at_ = 0;
    void SelectTransport(int64_t now);
    void Run();
    void Receive(const link_frame_t& frame);
    void ReceiveGuard(const link_frame_t& frame);
    void Send(uint8_t type, int throttle = 0, int steer = 0);
    void SendVoiceDiagnostic(uint32_t diagnostic);
    void ClearLocked(const char* event);
    State Snapshot();
    bool QueueGpioDiagnostic(int pin, int pair, std::string& error);
};
