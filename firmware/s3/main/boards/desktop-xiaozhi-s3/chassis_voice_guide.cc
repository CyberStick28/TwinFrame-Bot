#include "chassis_voice_guide.h"
#include <esp_log.h>
#include <esp_timer.h>
#include <string_view>
#include "application.h"

namespace {
constexpr char kTag[] = "ChassisVoice";
#define DECLARE_CLIP(name)                                                        \
    extern const unsigned char name##_start[] asm("_binary_" #name "_ogg_start"); \
    extern const unsigned char name##_end[] asm("_binary_" #name "_ogg_end")
DECLARE_CLIP(xz_guard_front);
DECLARE_CLIP(xz_guard_rear);
DECLARE_CLIP(xz_guard_fault);
DECLARE_CLIP(xz_guard_unlocked);
DECLARE_CLIP(xz_guard_unsafe);
#undef DECLARE_CLIP

std::string_view Sound(ProtectionNotice notice) {
    const unsigned char *start = nullptr, *end = nullptr;
    switch (notice) {
        case ProtectionNotice::FrontStop:
            start = xz_guard_front_start;
            end = xz_guard_front_end;
            break;
        case ProtectionNotice::RearStop:
            start = xz_guard_rear_start;
            end = xz_guard_rear_end;
            break;
        case ProtectionNotice::SensorFault:
            start = xz_guard_fault_start;
            end = xz_guard_fault_end;
            break;
        case ProtectionNotice::Unlocked:
            start = xz_guard_unlocked_start;
            end = xz_guard_unlocked_end;
            break;
        case ProtectionNotice::UnlockUnsafe:
            start = xz_guard_unsafe_start;
            end = xz_guard_unsafe_end;
            break;
        default:
            return {};
    }
    return {reinterpret_cast<const char*>(start), size_t(end - start)};
}

const char* Caption(ProtectionNotice notice) {
    switch (notice) {
        case ProtectionNotice::FrontStop:
            return "前方未检测到可靠桌面或超出安全距离，已停车锁定。确认安全后直接说“确认安全并解锁"
                   "”。";
        case ProtectionNotice::RearStop:
            return "后方未检测到可靠桌面或超出安全距离，已停车锁定。确认安全后直接说“确认安全并解锁"
                   "”。";
        case ProtectionNotice::SensorFault:
            return "测距异常，已停车锁定。检测恢复并确认安全后，直接说“确认安全并解锁”。";
        case ProtectionNotice::Unlocked:
            return "已解锁并保持停车。请继续说出移动指令。";
        case ProtectionNotice::UnlockUnsafe:
            return "当前读数不安全，不能解锁。请放回安全位置后重试。";
        default:
            return "";
    }
}
}  // namespace

bool ChassisVoiceGuide::Start(std::function<bool(ProtectionNotice)> still_available) {
    still_available_ = std::move(still_available);
    // Keep the latest pending state, not an unbounded queue of obsolete warnings.
    queue_ = xQueueCreate(1, sizeof(ProtectionNotice));
    if (!queue_)
        return false;
    if (xTaskCreate([](void* p) { static_cast<ChassisVoiceGuide*>(p)->Run(); }, "chassis_voice",
                    4096, this, 2, &task_) != pdPASS) {
        vQueueDelete(queue_);
        queue_ = nullptr;
        return false;
    }
    return true;
}

void ChassisVoiceGuide::Notify(ProtectionNotice notice) {
    if (queue_ && notice != ProtectionNotice::None) {
        pending_notice_ = uint8_t(notice);
        phase_ = 1;  // queued
        xQueueOverwrite(queue_, &notice);
    }
}

uint32_t ChassisVoiceGuide::Diagnostic() const {
    return uint32_t(active_notice_.load()) | (uint32_t(phase_.load()) << 8) |
           ((uint32_t(Application::GetInstance().GetDeviceState()) & 15) << 16) |
           ((uint32_t(pending_notice_.load()) & 15) << 20);
}

void ChassisVoiceGuide::Run() {
    for (;;) {
        ProtectionNotice notice;
        if (xQueueReceive(queue_, &notice, pdMS_TO_TICKS(100)) != pdPASS) {
            if (phase_ == 4 && Application::GetInstance().GetDeviceState() != kDeviceStateNotifying)
                phase_ = 5;  // local notification state ended (not a mechanical/audio sensor)
            continue;
        }
        const int64_t until = esp_timer_get_time() + 30000000;
        bool started = false;
        while (esp_timer_get_time() < until) {
            ProtectionNotice latest;
            if (xQueueReceive(queue_, &latest, 0) == pdPASS)
                notice = latest;
            pending_notice_ = uint8_t(notice);
            // A transient ownership/detection change must not permanently discard an alarm.
            // Retry within the existing bound; never play a notice unless it is still relevant.
            if (!still_available_ || !still_available_(notice)) {
                phase_ = 3;
                vTaskDelay(pdMS_TO_TICKS(100));
                continue;
            }
            phase_ = 2;  // waiting for the application main loop
            Application::GetInstance().Schedule([this, notice]() {
                const bool ok = still_available_ && still_available_(notice) &&
                                Application::GetInstance().TryStartLocalNotification(
                                    Sound(notice), Caption(notice), true);
                if (ok) {
                    active_notice_ = uint8_t(notice);
                    uint8_t expected = uint8_t(notice);
                    pending_notice_.compare_exchange_strong(expected, 0);
                    phase_ = 4;  // playback started
                } else {
                    phase_ = 3;  // main loop ran, but notification was busy/unavailable
                }
                xTaskNotify(task_, ok ? 1 : 2, eSetValueWithOverwrite);
            });
            uint32_t result = 0;
            // Exactly one outstanding main-loop callback; never flood its scheduling deque.
            xTaskNotifyWait(0, UINT32_MAX, &result, portMAX_DELAY);
            if (result == 1) {
                started = true;
                ESP_LOGI(kTag, "START notice=%d local_flash_audio", int(notice));
                break;
            }
            vTaskDelay(pdMS_TO_TICKS(100));
        }
        if (!started)
            phase_ = 6;  // discarded after timeout or ownership change
        if (!started) {
            uint8_t expected = uint8_t(notice);
            pending_notice_.compare_exchange_strong(expected, 0);
        }
        if (!started)
            ESP_LOGW(kTag, "Notice %d skipped: path changed or playback busy", int(notice));
    }
}
