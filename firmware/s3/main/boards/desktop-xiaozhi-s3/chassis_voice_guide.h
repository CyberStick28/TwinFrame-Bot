#pragma once
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>
#include <atomic>
#include <functional>
#include "protection_notice.h"

class ChassisVoiceGuide {
public:
    bool Start(std::function<bool(ProtectionNotice)> still_available);
    void Notify(ProtectionNotice notice);
    uint32_t Diagnostic() const;

private:
    QueueHandle_t queue_ = nullptr;
    TaskHandle_t task_ = nullptr;
    std::function<bool(ProtectionNotice)> still_available_;
    std::atomic<uint8_t> active_notice_{0}, pending_notice_{0}, phase_{0};
    void Run();
};
