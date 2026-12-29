#include "chassis_link.h"
#include <driver/uart.h>
#include <esp_log.h>
#include <esp_random.h>
#include <esp_timer.h>
#include "config.h"

namespace {
constexpr int64_t kLinkTimeoutUs = 350000;
constexpr int64_t kSendIntervalUs = 100000;
constexpr uint8_t kEmergency = 2;
constexpr uint8_t kArmed = 16;
constexpr char kTag[] = "ChassisLink";
}  // namespace

ChassisLink::State ChassisLink::Snapshot() {
    portENTER_CRITICAL(&lock_);
    State result = state_;
    portEXIT_CRITICAL(&lock_);
    return result;
}

void ChassisLink::ClearLocked(const char* event) {
    state_.throttle = state_.steer = 0;
    state_.deadline = 0;
    state_.probe_pin = -1;
    state_.probe_pair = 0;
    ++state_.intent;
    state_.event = event;
}

bool ChassisLink::Start() {
    if (!link_protocol_selftest()) {
        ESP_LOGE(kTag, "Protocol selftest failed; chassis disabled, voice remains available");
        return false;
    }
    if (!guard_.Start())
        ESP_LOGE(kTag, "Direct range worker unavailable; direct movement will remain blocked");
    uart_config_t config = {};
    config.baud_rate = 115200;
    config.data_bits = UART_DATA_8_BITS;
    config.parity = UART_PARITY_DISABLE;
    config.stop_bits = UART_STOP_BITS_1;
    config.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
    config.source_clk = UART_SCLK_DEFAULT;
    esp_err_t err = uart_driver_install(UART_NUM_1, 2048, 0, 0, nullptr, 0);
    if (err == ESP_OK)
        err = uart_param_config(UART_NUM_1, &config);
    if (err == ESP_OK)
        err = uart_set_pin(UART_NUM_1, CHASSIS_UART_TX, CHASSIS_UART_RX, UART_PIN_NO_CHANGE,
                           UART_PIN_NO_CHANGE);
    if (err != ESP_OK) {
        ESP_LOGE(kTag, "UART unavailable: %s", esp_err_to_name(err));
        return false;
    }
    session_ = esp_random();
    if (!session_)
        session_ = 1;
    if (xTaskCreate([](void* p) { static_cast<ChassisLink*>(p)->Run(); }, "chassis_link", 4096,
                    this, 4, &task_) != pdPASS) {
        ESP_LOGE(kTag, "Cannot create chassis task");
        return false;
    }
    ESP_LOGI(kTag, "Protocol selftest PASS; UART1 TX43 RX44; no automatic movement");
    return true;
}

void ChassisLink::SetNetworkAvailable(bool available) {
    portENTER_CRITICAL(&lock_);
    if (state_.network && !available) {
        ClearLocked("network_lost");
        state_.resume_pending = false;
        state_.stop_pending = state_.online && state_.mode == 0;
    }
    state_.network = available;
    portEXIT_CRITICAL(&lock_);
}

bool ChassisLink::HasProtectionVoice() {
    const auto s = Snapshot();
    return (s.transport == ChassisTransport::Direct && guard_.HasSeenLowerDevices()) ||
           (s.transport == ChassisTransport::Uart && s.online && s.guard_time &&
            esp_timer_get_time() - s.guard_time < 1000000);
}

bool ChassisLink::IsProtectionNoticeCurrent(ProtectionNotice notice) {
    const auto s = Snapshot();
    if (s.transport == ChassisTransport::Direct)
        return guard_.IsNoticeCurrent(notice);
    if (s.transport != ChassisTransport::Uart || !s.online || !s.guard_time ||
        esp_timer_get_time() - s.guard_time > 1000000)
        return false;
    const auto flags = s.c3_guard.flags;
    switch (notice) {
        case ProtectionNotice::FrontStop:
            return flags & GUARD_FRONT_LOCKED;
        case ProtectionNotice::RearStop:
            return flags & GUARD_REAR_LOCKED;
        case ProtectionNotice::SensorFault:
            return (flags & (GUARD_FRONT_LOCKED | GUARD_REAR_LOCKED)) &&
                   s.c3_guard.notice == GUARD_NOTICE_FAULT;
        case ProtectionNotice::Unlocked:
            return !(flags & (GUARD_FRONT_LOCKED | GUARD_REAR_LOCKED)) &&
                   s.c3_guard.notice == GUARD_NOTICE_UNLOCKED;
        case ProtectionNotice::UnlockUnsafe:
            return s.c3_guard.notice == GUARD_NOTICE_UNSAFE;
        default:
            return false;
    }
}

bool ChassisLink::QueueMotion(int throttle, int steer, int duration_ms, std::string& error) {
    const int max_duration_ms = steer == 0 ? kMaxStraightDurationMs : kMaxTurnDurationMs;
    if (throttle < -1000 || throttle > 1000 || steer < -1000 || steer > 1000 || duration_ms < 300 ||
        duration_ms > max_duration_ms) {
        error = "运动参数超出范围，下体未执行";
        return false;
    }
    const auto path = Snapshot();
    if (path.transport == ChassisTransport::Uart && path.online) {
        const auto flags = path.c3_guard.flags;
        if (!path.guard_time || esp_timer_get_time() - path.guard_time > kLinkTimeoutUs) {
            error = "C3保护状态暂时未知，保持停车；请等待串口状态恢复，不能当作保护关闭";
            return false;
        }
        if ((flags & GUARD_READY_MASK) != GUARD_READY_MASK || (flags & GUARD_BUSY)) {
            error = "C3防跌落保护常开，但测距未就绪或未标定，保持停车";
            return false;
        }
        if (((flags & GUARD_FRONT_LOCKED) && throttle > 0) ||
            ((flags & GUARD_REAR_LOCKED) && throttle < 0)) {
            error = "C3防跌落已锁定，请用户确认安全并解锁；未执行运动";
            return false;
        }
        if (steer && !throttle) {
            error = "防跌落保护模式不允许原地转向";
            return false;
        }
    }
    if (path.transport == ChassisTransport::Direct) {
        unsigned cap;
        if (!guard_.Filter(throttle, steer, cap)) {
            error = guard_.MotionError();
            return false;
        }
    }
    const int64_t now = esp_timer_get_time();
    const char* failure = nullptr;
    portENTER_CRITICAL(&lock_);
    if (!state_.network)
        failure = "上体网络未连接，下体未执行";
    else if (!(state_.transport == ChassisTransport::Direct && state_.direct_ready) &&
             (!state_.online || now - state_.ack_time > kLinkTimeoutUs))
        failure = "下体未连接或已失联，下体未执行";
    else if (state_.mode != 0)
        failure = "手机正在控制，下体未执行；请先在手机选择上体控制";
    else if (state_.stop_pending || state_.resume_pending || state_.guard_ack_waiting)
        failure = "控制请求处理中，请先查询下体状态";
    else if (state_.flags & kEmergency)
        failure = "已停车锁定，下体未执行；请明确要求恢复上体控制，或在手机选择上体控制恢复";
    else {
        ++state_.intent;
        state_.throttle = throttle;
        state_.steer = steer;
        state_.probe_pin = -1;
        state_.probe_pair = 0;
        state_.deadline = now + int64_t(duration_ms) * 1000;
        state_.event = "queued_not_yet_confirmed";
    }
    portEXIT_CRITICAL(&lock_);
    if (failure)
        error = failure;
    else
        ESP_LOGI(kTag, "Motion request throttle=%d steer=%d duration_ms=%d", throttle, steer,
                 duration_ms);
    return failure == nullptr;
}

bool ChassisLink::Stop(std::string& error) {
    const int64_t now = esp_timer_get_time();
    const char* failure = nullptr;
    portENTER_CRITICAL(&lock_);
    ClearLocked("normal_stop_requested");
    state_.resume_pending = false;
    // Leave an existing emergency latch intact, but ordinary stopping never creates one.
    if (state_.transport == ChassisTransport::Direct && state_.direct_ready) {
        // Worker writes zero within the next control tick.
    } else if (!state_.online || now - state_.ack_time > kLinkTimeoutUs)
        failure = "下体未连接，无法确认停车";
    else if (state_.mode != 0)
        failure = "手机正在控制；已取消上体任务，但未干预手机控制";
    portEXIT_CRITICAL(&lock_);
    if (failure)
        error = failure;
    ESP_LOGI(kTag, "Normal stop requested, no new emergency latch");
    return failure == nullptr;
}

bool ChassisLink::QueueGpioProbe(int pin, std::string& error) {
    return QueueGpioDiagnostic(pin, 0, error);
}

bool ChassisLink::QueueGpioPair(bool forward, std::string& error) {
    return QueueGpioDiagnostic(-1, forward ? 1 : -1, error);
}

bool ChassisLink::QueueGpioDiagnostic(int pin, int pair, std::string& error) {
    // Raw probes bypass PWM caps and direction rules; no longer expose them in the guarded build.
    (void)pin;
    (void)pair;
    error = "防跌落版本不执行裸GPIO运动诊断，请使用受保护的前进或后退指令";
    return false;
}

bool ChassisLink::QueueOwnershipTest(std::string& error) {
    bool allowed;
    portENTER_CRITICAL(&lock_);
    allowed = state_.transport == ChassisTransport::Direct && state_.direct_ready &&
              !state_.deadline && !state_.left && !state_.right;
    if (allowed)
        state_.ownership_test = true;
    portEXIT_CRITICAL(&lock_);
    if (!allowed)
        error = "接管自检仅在S3直控已就绪且停车时执行，不发运动或解锁";
    return allowed;
}

bool ChassisLink::QueueMotorRecoveryTest(std::string& error) {
    bool allowed;
    portENTER_CRITICAL(&lock_);
    allowed = state_.transport == ChassisTransport::Direct && state_.direct_ready &&
              !state_.deadline && !state_.left && !state_.right;
    if (allowed)
        state_.motor_recovery_test = true;
    portEXIT_CRITICAL(&lock_);
    if (!allowed)
        error = "恢复自检只允许S3直控已就绪且停车时执行；不会驱动电机";
    return allowed;
}

bool ChassisLink::QueueGuardCommand(const std::string& command, std::string& error) {
    const auto s = Snapshot();
    if (s.transport == ChassisTransport::Direct)
        return guard_.QueueCommand(command, !s.deadline && !s.left && !s.right, error);
    if (s.transport != ChassisTransport::Uart || !s.online || !s.guard_time ||
        esp_timer_get_time() - s.guard_time > kLinkTimeoutUs) {
        error = "C3保护状态暂时未知，未提交保护操作；请等待串口状态恢复";
        return false;
    }
    if (command == "GUARD_ENABLE")
        return (s.c3_guard.flags & GUARD_ENABLED) != 0;  // Compatibility only; always on.
    if (command != "GUARD_ACK") {
        error = "C3保护常开；参数和标定请使用手机设置，不能通过上体关闭";
        return false;
    }
    if (s.mode != 0 || s.deadline || s.left || s.right || s.guard_ack_waiting) {
        error = "安全解锁仅允许上体控制且已经停车时执行；手机控制请用手机解锁";
        return false;
    }
    portENTER_CRITICAL(&lock_);
    ClearLocked("c3_guard_ack_queued_no_motion");
    state_.guard_ack_pending = true;
    state_.guard_ack_waiting = true;
    state_.guard_ack_deadline = esp_timer_get_time() + 2000000;
    portEXIT_CRITICAL(&lock_);
    return true;
}

bool ChassisLink::EmergencyStop(std::string& error) {
    const int64_t now = esp_timer_get_time();
    const char* failure = nullptr;
    portENTER_CRITICAL(&lock_);
    ClearLocked("stop_requested");
    state_.resume_pending = false;
    if (state_.transport == ChassisTransport::Direct && state_.direct_ready) {
        state_.flags |= kEmergency;
        state_.stop_pending = false;
    } else if (!state_.online || now - state_.ack_time > kLinkTimeoutUs)
        failure = "下体未连接，无法确认停车";
    else if (state_.mode != 0)
        failure = "手机正在控制；已取消上体任务，但未干预手机控制";
    else
        state_.stop_pending = true;
    portEXIT_CRITICAL(&lock_);
    if (failure)
        error = failure;
    return failure == nullptr;
}

bool ChassisLink::Resume(std::string& error) {
    const int64_t now = esp_timer_get_time();
    const char* failure = nullptr;
    portENTER_CRITICAL(&lock_);
    if (!state_.network)
        failure = "上体网络未连接，未恢复";
    else if (!(state_.transport == ChassisTransport::Direct && state_.direct_ready) &&
             (!state_.online || now - state_.ack_time > kLinkTimeoutUs))
        failure = "下体未连接，未恢复";
    else if (state_.mode != 0)
        failure = "手机正在控制，不能从上体夺取控制权";
    else {
        ClearLocked("resume_requested_without_motion");
        state_.stop_pending = false;
        state_.resume_pending = state_.transport != ChassisTransport::Direct;
        if (state_.transport == ChassisTransport::Direct)
            state_.flags &= ~kEmergency;
    }
    portEXIT_CRITICAL(&lock_);
    if (failure)
        error = failure;
    return failure == nullptr;
}

void ChassisLink::ReceiveGuard(const link_frame_t& f) {
    if (f.type != LINK_GUARD_STATUS && f.type != LINK_GUARD_RANGES && f.type != LINK_GUARD_BASES)
        return;
    const auto s = Snapshot();
    if (!s.online || f.session != session_ || f.seq != sequence_ || !have_ack_ ||
        f.seq != acknowledged_ || esp_timer_get_time() - s.ack_time > kLinkTimeoutUs)
        return;
    ProtectionNotice notice = ProtectionNotice::None;
    portENTER_CRITICAL(&lock_);
    if (f.type == LINK_GUARD_STATUS && f.data[3] == GUARD_LINK_VERSION &&
        f.data[1] <= GUARD_NOTICE_UNSAFE) {
        const uint8_t old_flags = state_.c3_guard.flags;
        const bool changed = !state_.guard_event_seen || state_.c3_guard.event_id != f.data[2];
        const bool seen = state_.guard_event_seen;
        state_.guard_time = esp_timer_get_time();
        state_.guard_event_seen = true;
        state_.c3_guard.flags = f.data[0];
        state_.c3_guard.notice = f.data[1];
        state_.c3_guard.event_id = f.data[2];
        const bool blocked = (f.data[0] & GUARD_READY_MASK) != GUARD_READY_MASK ||
                             (f.data[0] & GUARD_BUSY) ||
                             ((f.data[0] & GUARD_FRONT_LOCKED) && state_.throttle > 0) ||
                             ((f.data[0] & GUARD_REAR_LOCKED) && state_.throttle < 0);
        if (state_.deadline && blocked)
            ClearLocked("c3_guard_stopped_new_command_required");
        if (changed && f.data[1] &&
            (seen || state_.guard_ack_waiting || f.data[1] <= GUARD_NOTICE_FAULT))
            notice = static_cast<ProtectionNotice>(f.data[1]);
        // A latched-risk transition must be visible even with an older C3 that missed its notice.
        const uint8_t new_locks = f.data[0] & ~old_flags & (GUARD_FRONT_LOCKED | GUARD_REAR_LOCKED);
        if (notice == ProtectionNotice::None && new_locks) {
            notice = new_locks == GUARD_FRONT_LOCKED  ? ProtectionNotice::FrontStop
                     : new_locks == GUARD_REAR_LOCKED ? ProtectionNotice::RearStop
                                                      : ProtectionNotice::SensorFault;
        }
        if (state_.guard_ack_waiting && changed &&
            (f.data[1] == GUARD_NOTICE_UNLOCKED || f.data[1] == GUARD_NOTICE_UNSAFE)) {
            state_.guard_ack_pending = state_.guard_ack_waiting = false;
            state_.event = f.data[1] == GUARD_NOTICE_UNLOCKED ? "c3_guard_unlocked_stays_stopped"
                                                              : "c3_guard_unlock_unsafe";
        }
    } else if (f.type == LINK_GUARD_RANGES) {
        state_.c3_guard.front_mm = f.data[0] | (uint16_t(f.data[1]) << 8);
        state_.c3_guard.rear_mm = f.data[2] | (uint16_t(f.data[3]) << 8);
    } else if (f.type == LINK_GUARD_BASES) {
        state_.c3_guard.front_base_mm = f.data[0] | (uint16_t(f.data[1]) << 8);
        state_.c3_guard.rear_base_mm = f.data[2] | (uint16_t(f.data[3]) << 8);
    }
    portEXIT_CRITICAL(&lock_);
    if (notice != ProtectionNotice::None && protection_notifier_)
        protection_notifier_(notice);
}

void ChassisLink::Receive(const link_frame_t& f) {
    if (f.type != LINK_STATUS) {
        ReceiveGuard(f);
        return;
    }
    if (f.type != LINK_STATUS || f.session != session_ || f.data[0] > 1 || f.seq != sequence_ ||
        (have_ack_ && !link_seq_newer(f.seq, acknowledged_)))
        return;
    acknowledged_ = f.seq;
    have_ack_ = true;
    // A valid C3 response always wins, even if its detection wire was lost.
    if (Snapshot().transport == ChassisTransport::Direct)
        direct_.Release();
    guard_.SetOwned(false);
    portENTER_CRITICAL(&lock_);
    const bool disarmed = (state_.flags & kArmed) && !(f.data[1] & kArmed);
    state_.online = true;
    state_.ack_time = esp_timer_get_time();
    state_.mode = f.data[0];
    state_.flags = f.data[1];
    state_.left = static_cast<int8_t>(f.data[2]);
    state_.right = static_cast<int8_t>(f.data[3]);
    if (state_.mode != 0) {
        ClearLocked("phone_control");
        state_.resume_pending = false;
    } else if (state_.flags & kEmergency)
        ClearLocked("stop_locked");
    else if (disarmed)
        ClearLocked("new_enable_required");
    portEXIT_CRITICAL(&lock_);
}

void ChassisLink::Send(uint8_t type, int throttle, int steer) {
    link_frame_t f = {};
    f.type = type;
    f.session = session_;
    f.seq = ++sequence_;
    if (type == LINK_DRIVE) {
        f.data[0] = throttle;
        f.data[1] = static_cast<uint16_t>(throttle) >> 8;
        f.data[2] = steer;
        f.data[3] = static_cast<uint16_t>(steer) >> 8;
    }
    uint8_t bytes[LINK_FRAME_SIZE];
    link_encode(&f, bytes);
    uart_write_bytes(UART_NUM_1, bytes, sizeof(bytes));
}

void ChassisLink::SendVoiceDiagnostic(uint32_t diagnostic) {
    link_frame_t f{};
    f.type = LINK_VOICE_DIAG;
    f.session = session_;
    f.seq = sequence_;  // Piggyback only. Never advance the control/heartbeat sequence.
    f.data[0] = diagnostic >> 24;
    f.data[1] = diagnostic;
    f.data[2] = diagnostic >> 8;
    f.data[3] = diagnostic >> 16;
    uint8_t bytes[LINK_FRAME_SIZE];
    link_encode(&f, bytes);
    uart_write_bytes(UART_NUM_1, bytes, sizeof(bytes));
}

void ChassisLink::SelectTransport(int64_t now) {
    const State old = Snapshot();
    const bool fresh = old.online && now - old.ack_time <= kLinkTimeoutUs;
    const bool detected = gpio_get_level(BODY_PRESENT_GPIO);
    const auto next = selector_.Select(detected, fresh, now);
    if (old.transport == next) {
        if (next == ChassisTransport::Direct && !old.direct_ready) {
            if (!direct_retry_safe_since_)
                direct_retry_safe_since_ = now;
            if (now - direct_retry_safe_since_ >= 2000000 && now >= direct_retry_at_) {
                direct_retry_at_ = now + 1000000;
                const bool acquired = direct_.Acquire();
                if (acquired)
                    guard_.SetOwned(true);  // No-op when already owned: preserves guard/latches.
                portENTER_CRITICAL(&lock_);
                ClearLocked(acquired ? "motor_recovered_new_command_required"
                                     : "motor_recovery_retry_wait");
                state_.direct_ready = acquired;
                state_.left = state_.right = 0;
                state_.flags &= ~(kArmed | 4);
                if (acquired)
                    ++state_.motor_recoveries;
                portEXIT_CRITICAL(&lock_);
                ESP_LOGW(kTag, "Motor recovery ready=%d; old goal discarded, outputs zero",
                         acquired);
            }
        } else {
            direct_retry_safe_since_ = 0;
            direct_retry_at_ = 0;
        }
        return;
    }
    direct_retry_safe_since_ = 0;
    direct_retry_at_ = 0;
    direct_.Release();
    guard_.SetOwned(false);
    const bool acquired = next == ChassisTransport::Direct && direct_.Acquire();
    guard_.SetOwned(acquired);
    portENTER_CRITICAL(&lock_);
    ClearLocked(next == ChassisTransport::Direct ? "direct_selected_new_command_required"
                : next == ChassisTransport::Uart ? "uart_selected_new_command_required"
                                                 : "waiting_for_c3");
    state_.transport = next;
    state_.direct_ready = acquired;
    state_.guard_ack_pending = state_.guard_ack_waiting = false;
    if (next != ChassisTransport::Uart) {
        state_.guard_time = 0;
        state_.guard_event_seen = false;
    }
    state_.stop_pending = state_.resume_pending = false;
    if (next != ChassisTransport::Uart) {
        state_.mode = 0;
        state_.flags = 0;
        state_.left = state_.right = 0;
    }
    portEXIT_CRITICAL(&lock_);
    ESP_LOGI(kTag, "Transport=%s detect14=%d uart_fresh=%d direct_ready=%d; goals cleared",
             next == ChassisTransport::Direct ? "direct"
             : next == ChassisTransport::Uart ? "uart"
                                              : "waiting",
             detected, fresh, acquired);
}

void ChassisLink::Run() {
    link_parser_t parser = {};
    uint8_t bytes[128];
    int64_t next_send = 0;
    unsigned armed_intent = 0;
    uint32_t last_voice_diagnostic = ~0U;
    int64_t next_voice_diagnostic = 0;
    while (true) {
        const int n = uart_read_bytes(UART_NUM_1, bytes, sizeof(bytes), pdMS_TO_TICKS(10));
        if (n > 0) {
            link_feed(
                &parser, bytes, n,
                [](const link_frame_t* f, void* p) { static_cast<ChassisLink*>(p)->Receive(*f); },
                this);
        }
        const int64_t now = esp_timer_get_time();
        bool test_handoff = false;
        portENTER_CRITICAL(&lock_);
        if (state_.ownership_test) {
            state_.ownership_test = false;
            test_handoff = state_.transport == ChassisTransport::Direct && state_.direct_ready &&
                           !state_.deadline && !state_.left && !state_.right;
            if (test_handoff) {
                ClearLocked("ownership_test_stopped");
                state_.transport = ChassisTransport::Waiting;
                state_.direct_ready = false;
                state_.flags &= ~(kArmed | 4);
            }
        }
        portEXIT_CRITICAL(&lock_);
        if (test_handoff) {
            direct_.Release();
            guard_.SetOwned(false);
            selector_ = TransportSelector{};
            ESP_LOGW(kTag, "Ownership selftest: relinquished while stopped, no movement/unlock");
        }
        bool test_release = false;
        portENTER_CRITICAL(&lock_);
        if (state_.motor_recovery_test) {
            state_.motor_recovery_test = false;
            test_release = state_.transport == ChassisTransport::Direct && state_.direct_ready &&
                           !state_.deadline && !state_.left && !state_.right;
            if (test_release) {
                ClearLocked("motor_recovery_test_no_motion");
                state_.direct_ready = false;
                state_.direct_failure = "local_zero_motion_recovery_test";
                state_.flags &= ~(kArmed | 4);
            }
        }
        portEXIT_CRITICAL(&lock_);
        if (test_release) {
            direct_.Release();
            ESP_LOGW(kTag, "Motor recovery selftest: released while stopped; no movement");
        }
        SelectTransport(now);
        portENTER_CRITICAL(&lock_);
        if (state_.online && now - state_.ack_time > kLinkTimeoutUs) {
            state_.online = false;
            ClearLocked("link_lost");
            state_.stop_pending = false;
            state_.resume_pending = false;
            have_ack_ = false;
            state_.guard_time = 0;
            state_.guard_event_seen = false;
            state_.guard_ack_pending = state_.guard_ack_waiting = false;
            parser.used = 0;
        }
        if (state_.deadline && now >= state_.deadline)
            ClearLocked("duration_completed");
        if (state_.guard_ack_waiting && now >= state_.guard_ack_deadline) {
            state_.guard_ack_pending = state_.guard_ack_waiting = false;
            state_.event = "c3_guard_ack_timeout_no_motion";
        }
        State s = state_;
        if (now >= next_send && s.guard_ack_pending)
            state_.guard_ack_pending = false;
        if (now >= next_send && s.stop_pending)
            state_.stop_pending = false;
        if (now >= next_send && s.resume_pending && !s.stop_pending)
            state_.resume_pending = false;
        portEXIT_CRITICAL(&lock_);
        if (s.transport == ChassisTransport::Direct && s.direct_ready) {
            bool active = s.deadline > now && s.network && !(s.flags & kEmergency);
            unsigned pwm_cap = 0;
            const char* block_reason = "none";
            const bool allowed = guard_.Filter(active ? s.throttle : 0, active ? s.steer : 0,
                                               pwm_cap, &block_reason);
            if (active && (!allowed || s.probe_pair || s.probe_pin >= 0)) {
                portENTER_CRITICAL(&lock_);
                ClearLocked(!allowed ? block_reason : "raw_gpio_probe_blocked_by_protection");
                portEXIT_CRITICAL(&lock_);
                active = false;
            }
            bool ready;
            if (active && s.probe_pair)
                ready = direct_.ProbePair(s.probe_pair > 0, s.intent, now);
            else if (active && s.probe_pin >= 0)
                ready = direct_.ProbeGpio(s.probe_pin, s.intent, now);
            else
                ready = direct_.Update(active ? s.throttle : 0, active ? s.steer : 0, s.intent, now,
                                       pwm_cap);
            portENTER_CRITICAL(&lock_);
            state_.direct_ready = ready;
            state_.left = direct_.LeftPercent();
            state_.right = direct_.RightPercent();
            state_.direct_boost_pad_bits = direct_.LastBoostPadBits();
            state_.direct_boost_sample_us = direct_.LastBoostSampleUs();
            if (ready && active && !(state_.flags & kEmergency))
                state_.flags |= kArmed;
            else
                state_.flags &= ~kArmed;
            if (state_.left || state_.right || (active && (s.probe_pin >= 0 || s.probe_pair)))
                state_.flags |= 4;
            else
                state_.flags &= ~4;
            if (!ready) {
                state_.direct_failure = direct_.LastFailure();
                ClearLocked("direct_disabled");
            }
            portEXIT_CRITICAL(&lock_);
        }
        // Braking above always precedes enqueueing a voice/UI notice.
        if (s.transport == ChassisTransport::Direct) {
            const auto notice = guard_.TakeNotice();
            if (notice != ProtectionNotice::None && protection_notifier_)
                protection_notifier_(notice);
        }
        if (now < next_send)
            continue;
        next_send = now + kSendIntervalUs;
        if (!s.online)
            Send(LINK_HELLO);
        else if (s.guard_ack_pending && s.mode == 0 && s.network)
            Send(LINK_GUARD_ACK);
        else if (s.stop_pending && s.mode == 0)
            Send(LINK_STOP);
        else if (s.resume_pending && s.mode == 0 && s.network)
            Send(LINK_ARM);
        else if (s.deadline > now && s.network && s.mode == 0 && !(s.flags & kEmergency)) {
            if (armed_intent != s.intent) {
                armed_intent = s.intent;
                Send(LINK_ARM);
            } else if (s.flags & kArmed)
                Send(LINK_DRIVE, s.throttle, s.steer);
            else
                Send(LINK_DRIVE);
        } else
            Send(LINK_DRIVE);
        if (s.transport == ChassisTransport::Uart && s.online && protection_diagnostics_) {
            const uint32_t diagnostic = (protection_diagnostics_() & 0x00ffffffU) |
                                        (uint32_t(Snapshot().c3_guard.event_id) << 24);
            if (diagnostic != last_voice_diagnostic || now >= next_voice_diagnostic) {
                SendVoiceDiagnostic(diagnostic);
                last_voice_diagnostic = diagnostic;
                next_voice_diagnostic = now + 1000000;
            }
        }
    }
}

cJSON* ChassisLink::StatusJson() {
    const State s = Snapshot();
    const int64_t age = s.ack_time ? esp_timer_get_time() - s.ack_time : -1;
    cJSON* root = cJSON_CreateObject();
    if (!root)
        return nullptr;
    cJSON_AddBoolToObject(root, "online", s.online && age >= 0 && age <= kLinkTimeoutUs);
    cJSON_AddStringToObject(root, "transport",
                            s.transport == ChassisTransport::Direct ? "direct"
                            : s.transport == ChassisTransport::Uart ? "uart"
                                                                    : "waiting");
    cJSON_AddStringToObject(root, "control_path_label",
                            s.transport == ChassisTransport::Direct ? "S3直控；当前没有C3串口通信"
                            : s.transport == ChassisTransport::Uart ? "通过串口由C3控制"
                                                                    : "等待连接；未执行运动");
    cJSON_AddBoolToObject(root, "c3_uart_online", s.online && age >= 0 && age <= kLinkTimeoutUs);
    cJSON_AddBoolToObject(root, "control_available",
                          (s.transport == ChassisTransport::Direct && s.direct_ready &&
                           guard_.HasSeenLowerDevices()) ||
                              (s.online && age >= 0 && age <= kLinkTimeoutUs));
    cJSON_AddBoolToObject(root, "c3_detected", gpio_get_level(BODY_PRESENT_GPIO));
    cJSON_AddBoolToObject(root, "direct_ready", s.direct_ready);
    cJSON_AddStringToObject(root, "last_direct_failure", s.direct_failure);
    cJSON_AddStringToObject(
        root, "direct_failure_note",
        "presence_high_during_update means C3 detection HIGH, not range failure; "
        "recovery discards old motion and requires a new command");
    cJSON_AddNumberToObject(root, "motor_recoveries", s.motor_recoveries);
    cJSON_AddNumberToObject(root, "gpio_probe_pin", s.probe_pin);
    cJSON_AddNumberToObject(root, "gpio_probe_pair", s.probe_pair);
    cJSON_AddNumberToObject(root, "last_direct_boost_pad_bits", s.direct_boost_pad_bits);
    cJSON_AddNumberToObject(
        root, "last_direct_boost_sample_age_ms",
        s.direct_boost_sample_us ? (esp_timer_get_time() - s.direct_boost_sample_us) / 1000 : -1);
    cJSON_AddStringToObject(root, "pad_bit_order",
                            "bit0..3=GPIO4/5/6/7=IN1/2/3/4; GPIO sample, not wheel feedback");
    cJSON_AddStringToObject(root, "direct_base_presence",
                            guard_.HasSeenLowerDevices() ? "range_devices_seen_this_boot"
                                                         : "no_range_devices_seen_this_boot");
    cJSON_AddBoolToObject(root, "phone_control_available",
                          s.transport == ChassisTransport::Uart && s.online);
    const bool remote_fresh = s.online && age >= 0 && age <= kLinkTimeoutUs && s.guard_time &&
                              esp_timer_get_time() - s.guard_time <= kLinkTimeoutUs;
    bool protection_known = false;
    bool cliff_locked = false;
    if (cJSON* cliff = guard_.StatusJson()) {
        if (s.transport == ChassisTransport::Direct) {
            protection_known = true;
            cliff_locked = cJSON_IsTrue(cJSON_GetObjectItemCaseSensitive(cliff, "front_latched")) ||
                           cJSON_IsTrue(cJSON_GetObjectItemCaseSensitive(cliff, "rear_latched"));
            const bool ready = cJSON_IsTrue(cJSON_GetObjectItemCaseSensitive(cliff, "ready"));
            const bool enabled = cJSON_IsTrue(cJSON_GetObjectItemCaseSensitive(cliff, "enabled"));
            const bool calibrated =
                cJSON_IsTrue(cJSON_GetObjectItemCaseSensitive(cliff, "front_calibrated")) &&
                cJSON_IsTrue(cJSON_GetObjectItemCaseSensitive(cliff, "rear_calibrated"));
            const bool seen = guard_.HasSeenLowerDevices();
            cJSON_AddStringToObject(
                root, "range_status",
                !seen         ? "未检测到下体测距设备：上体可独立使用，无需解锁；底盘不执行运动"
                : !ready      ? "S3测距未就绪或通信异常，自动恢复中，轮子停止"
                : !calibrated ? "S3测距就绪，尚未完成本机标定"
                : !enabled    ? "S3防跌落保护未启用"
                : cliff_locked
                    ? "未检测到可靠桌面或超出安全距离，已按跌落风险停车锁定；确认安全后解锁"
                    : "S3保护已启用，未锁定");
        } else {
            const bool fresh = s.transport == ChassisTransport::Uart && remote_fresh;
            protection_known = fresh;
            cliff_locked = fresh && (s.c3_guard.flags & (GUARD_FRONT_LOCKED | GUARD_REAR_LOCKED));
            cJSON_AddStringToObject(root, "range_status",
                                    !fresh
                                        ? "C3保护状态暂时未知，保持停车；不能当作保护关闭或已解锁"
                                    : cliff_locked ? "C3保护常开，方向锁定；确认安全后解锁"
                                    : (s.c3_guard.flags & GUARD_READY_MASK) != GUARD_READY_MASK
                                        ? "C3保护常开，测距未就绪或未标定，保持停车"
                                        : "C3保护常开，未锁定");
        }
        if (s.transport != ChassisTransport::Direct) {
            cJSON_Delete(cliff);
            cliff = cJSON_CreateObject();
            if (cliff) {
                cJSON_AddBoolToObject(cliff, "applies_to_current_path", false);
                cJSON_AddStringToObject(cliff, "owner", "c3; use c3_cliff");
            }
        }
        if (cliff)
            cJSON_AddItemToObject(root, "direct_cliff", cliff);
    } else
        cJSON_AddStringToObject(root, "range_status", "保护状态读取失败");
    cJSON* remote = cJSON_AddObjectToObject(root, "c3_cliff");
    if (remote) {
        const bool fresh = s.transport == ChassisTransport::Uart && remote_fresh;
        cJSON_AddBoolToObject(remote, "status_fresh", fresh);
        cJSON_AddNumberToObject(remote, "status_age_ms",
                                s.guard_time ? (esp_timer_get_time() - s.guard_time) / 1000 : -1);
        const auto add_remote_flag = [&](const char* name, uint8_t flag) {
            if (fresh)
                cJSON_AddBoolToObject(remote, name, s.c3_guard.flags & flag);
            else
                cJSON_AddNullToObject(remote, name);
        };
        add_remote_flag("enabled", GUARD_ENABLED);
        add_remote_flag("front_valid", GUARD_FRONT_VALID);
        add_remote_flag("rear_valid", GUARD_REAR_VALID);
        add_remote_flag("front_latched", GUARD_FRONT_LOCKED);
        add_remote_flag("rear_latched", GUARD_REAR_LOCKED);
        cJSON_AddNumberToObject(remote, "front_mm", s.c3_guard.front_mm);
        cJSON_AddNumberToObject(remote, "rear_mm", s.c3_guard.rear_mm);
        cJSON_AddNumberToObject(remote, "front_base_mm", s.c3_guard.front_base_mm);
        cJSON_AddNumberToObject(remote, "rear_base_mm", s.c3_guard.rear_base_mm);
        cJSON_AddBoolToObject(remote, "ack_pending", s.guard_ack_waiting);
    }
    cJSON_AddStringToObject(root, "controller", s.mode == 0 ? "upper" : "phone");
    const bool emergency_known = s.transport == ChassisTransport::Direct || remote_fresh;
    const bool emergency = emergency_known && (s.flags & kEmergency);
    cJSON_AddBoolToObject(root, "protection_status_known", protection_known);
    if (protection_known || emergency)
        cJSON_AddBoolToObject(root, "stop_locked", emergency || cliff_locked);
    else
        cJSON_AddNullToObject(root, "stop_locked");
    cJSON_AddStringToObject(root, "stop_lock_kind",
                            cliff_locked        ? "cliff"
                            : emergency         ? "emergency"
                            : !protection_known ? "unknown"
                                                : "none");
    cJSON_AddBoolToObject(root, "upper_armed", s.flags & kArmed);
    cJSON_AddBoolToObject(root, "network_ready", s.network);
    cJSON_AddNumberToObject(root, "reply_age_ms", age < 0 ? -1 : age / 1000);
    cJSON_AddNumberToObject(root, "left_percent", s.left);
    cJSON_AddNumberToObject(root, "right_percent", s.right);
    cJSON_AddBoolToObject(root, "request_pending", s.deadline > esp_timer_get_time());
    cJSON_AddNumberToObject(root, "max_straight_duration_ms", kMaxStraightDurationMs);
    cJSON_AddNumberToObject(root, "max_turn_duration_ms", kMaxTurnDurationMs);
    cJSON_AddStringToObject(root, "last_event", s.event);
    return root;
}
