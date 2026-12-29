#include "direct_cliff_guard.h"
#include <driver/gpio.h>
#include <esp_log.h>
#include <esp_timer.h>
#include <nvs.h>
#include <algorithm>
#include <cstdlib>
#include <cstring>
#include <sstream>
#include "config.h"
#include "continuous_cliff_policy.hpp"

namespace {
constexpr char kTag[] = "DirectCliff";
constexpr uint32_t kMagic = 0x434c4601;
constexpr gpio_num_t kXshut[] = {RANGE_FRONT_XSHUT, RANGE_REAR_XSHUT};
constexpr uint8_t kAddress[] = {0x30, 0x31};
constexpr cliff::Config kDefaults{true, {false, 0, 21, 50, 5}, {false, 0, 20, 50, 5}, 500, 650,
                                  450};
const char* BlockReason(cliff::Reason reason) {
    switch (reason) {
        case cliff::Reason::Uncalibrated:
            return "range_uncalibrated";
        case cliff::Reason::Edge:
            return "cliff_range_limit";
        case cliff::Reason::Invalid:
            return "range_invalid";
        case cliff::Reason::Stale:
            return "range_stale";
        case cliff::Reason::Latched:
            return "cliff_direction_locked";
        case cliff::Reason::TurnBlocked:
            return "protected_counter_rotation_blocked";
        default:
            return "guard_output_blocked";
    }
}
const char* TableSurfaceStatus(cliff::SideConfig config, cliff::Sample sample, bool ready,
                               uint64_t now, uint32_t stale_ms) {
    if (!ready)
        return "测距未就绪，保持停车";
    if (!config.calibrated)
        return "桌面基准待标定，保持停车";
    switch (cliff::assess(config, sample, now, stale_ms).reason) {
        case cliff::Reason::Invalid:
            return "未检测到可靠桌面，存在跌落风险";
        case cliff::Reason::Stale:
            return "桌面测距超时，存在跌落风险";
        case cliff::Reason::Edge:
            return "距离超过桌面安全范围，存在跌落风险";
        case cliff::Reason::Slow:
            return "距离偏离桌面基准，减速";
        default:
            return "距离在桌面安全范围内";
    }
}
}  // namespace

uint64_t DirectCliffGuard::Now() { return esp_timer_get_time() / 1000; }

bool DirectCliffGuard::ValidStored(cliff::Config c) {
    if ((c.front.calibrated && !c.front.reference_mm) ||
        (c.rear.calibrated && !c.rear.reference_mm) || c.stale_ms < 100 || c.stale_ms > 2000)
        return false;
    c.front.calibrated = c.rear.calibrated = true;
    if (!c.front.reference_mm)
        c.front.reference_mm = 1;
    if (!c.rear.reference_mm)
        c.rear.reference_mm = 1;
    return cliff::valid_config(c);
}

bool DirectCliffGuard::Start() {
    config_ = kDefaults;
    nvs_handle_t n;
    if (nvs_open("s3_cliff", NVS_READONLY, &n) == ESP_OK) {
        Saved saved{};
        size_t size = sizeof(saved);
        if (nvs_get_blob(n, "cfg_v1", &saved, &size) == ESP_OK && size == sizeof(saved) &&
            saved.magic == kMagic && ValidStored(saved.config))
            config_ = saved.config;
        nvs_close(n);
    }
    config_ = ContinuousProtection(config_);
    event_ = "uart_pins_high_impedance";
    return xTaskCreate([](void* p) { static_cast<DirectCliffGuard*>(p)->Run(); }, "direct_range",
                       8192, this, 2, &task_) == pdPASS;
}

bool DirectCliffGuard::Owns() const { return owned_.load() && !gpio_get_level(BODY_PRESENT_GPIO); }

void DirectCliffGuard::SetOwned(bool owned) {
    if (owned_.exchange(owned) == owned)
        return;
    portENTER_CRITICAL(&lock_);
    ++epoch_;
    config_ = ContinuousProtection(config_);
    ready_ = false;
    // Ownership changes never acknowledge an existing risk.
    pending_ = {};
    inject_failures_ = 0;
    notice_ = ProtectionNotice::None;
    for (unsigned i = 0; i < 2; ++i) {
        samples_[i] = {};
        count_[i] = next_[i] = 0;
    }
    event_ = owned ? "initializing_new_command_required" : "releasing_for_c3";
    portEXIT_CRITICAL(&lock_);
}

void DirectCliffGuard::Sample(unsigned side, bool valid, uint16_t mm) {
    portENTER_CRITICAL(&lock_);
    if (owned_.load()) {
        samples_[side] = {valid && mm > 0 && mm < 8190, mm, Now()};
        if (samples_[side].valid) {
            history_[side][next_[side]] = samples_[side];
            next_[side] = (next_[side] + 1) % 8;
            count_[side] = std::min(8U, count_[side] + 1);
        } else
            count_[side] = 0;
    }
    portEXIT_CRITICAL(&lock_);
}

void DirectCliffGuard::ReleaseSensors() {
    // Single-shot handles are idle here; only detach host handles, do not reset C3's devices.
    for (auto& sensor : sensors_) {
        if (sensor) {
            vl53l0x_destroy(sensor);
            sensor = nullptr;
        }
    }
    if (bus_) {
        i2c_del_master_bus(bus_);
        bus_ = nullptr;
    }
    gpio_config_t pins{};
    pins.pin_bit_mask = RANGE_XSHUT_MASK | (1ULL << RANGE_SCL) | (1ULL << RANGE_SDA);
    pins.mode = GPIO_MODE_INPUT;
    gpio_config(&pins);
    portENTER_CRITICAL(&lock_);
    ready_ = false;
    // Keep the last numeric readings for diagnosis, but never present them as fresh/valid.
    samples_[0].valid = samples_[1].valid = false;
    count_[0] = count_[1] = 0;
    portEXIT_CRITICAL(&lock_);
}

bool DirectCliffGuard::InitSensors() {
    if (!Owns())
        return false;
    portENTER_CRITICAL(&lock_);
    ++initialization_attempts_;
    portEXIT_CRITICAL(&lock_);
    gpio_set_level(RANGE_FRONT_XSHUT, 0);
    gpio_set_level(RANGE_REAR_XSHUT, 0);
    gpio_config_t pins{};
    pins.pin_bit_mask = RANGE_XSHUT_MASK;
    pins.mode = GPIO_MODE_INPUT_OUTPUT_OD;
    esp_err_t err = gpio_config(&pins);
    i2c_master_bus_config_t bus{};
    bus.i2c_port = I2C_NUM_1;
    bus.scl_io_num = RANGE_SCL;
    bus.sda_io_num = RANGE_SDA;
    bus.clk_source = I2C_CLK_SRC_DEFAULT;
    bus.glitch_ignore_cnt = 7;
    if (err == ESP_OK && Owns())
        err = i2c_new_master_bus(&bus, &bus_);
    else if (err == ESP_OK)
        err = ESP_ERR_INVALID_STATE;
    vTaskDelay(pdMS_TO_TICKS(10));
    if (err == ESP_OK && Owns()) {
        const auto probe = i2c_master_probe(bus_, 0x29, 100);
        if (probe != ESP_ERR_NOT_FOUND)
            err = ESP_ERR_INVALID_STATE;
    }
    for (unsigned i = 0; err == ESP_OK && i < 2; ++i) {
        if (!Owns()) {
            err = ESP_ERR_INVALID_STATE;
            break;
        }
        err = gpio_set_level(kXshut[i], 1);  // release to the module's pull-up, never drive high
        vTaskDelay(pdMS_TO_TICKS(10));
        if (err == ESP_OK)
            err = i2c_master_probe(bus_, 0x29, 100);
        if (err == ESP_OK)
            err = vl53l0x_create(&sensors_[i], bus_);
        if (err == ESP_OK)
            err = vl53l0x_set_address(sensors_[i], bus_, kAddress[i]);
        if (err == ESP_OK)
            err = i2c_master_probe(bus_, kAddress[i], 100);
        if (err == ESP_OK && i2c_master_probe(bus_, 0x29, 100) != ESP_ERR_NOT_FOUND)
            err = ESP_ERR_INVALID_STATE;
        if (err == ESP_OK && Owns())
            err = vl53l0x_init(sensors_[i]);
        else if (err == ESP_OK)
            err = ESP_ERR_INVALID_STATE;
        vl53l0x_ref_calibration_t ref{};
        if (err == ESP_OK)
            err = vl53l0x_perform_ref_calibration(sensors_[i], &ref);
        if (err == ESP_OK)
            err = vl53l0x_set_profile(sensors_[i], VL53L0X_PROFILE_HIGH_SPEED);
        if (err == ESP_OK)
            err = vl53l0x_set_mode(sensors_[i], VL53L0X_MODE_SINGLE);
        ESP_LOGI(kTag, "INIT side=%s address=0x%02x result=%s", i ? "rear" : "front", kAddress[i],
                 esp_err_to_name(err));
    }
    portENTER_CRITICAL(&lock_);
    const bool initialized = err == ESP_OK && Owns();
    if (initialized)
        lower_devices_seen_ = true;
    ready_ = false;  // A configured bus is not a fresh distance measurement.
    error_ = err;
    event_ =
        initialized ? "awaiting_first_pair_protection_always_on" : "init_failed_retrying_no_motion";
    portEXIT_CRITICAL(&lock_);
    return initialized;
}

bool DirectCliffGuard::IsNoticeCurrent(ProtectionNotice notice) {
    portENTER_CRITICAL(&lock_);
    bool relevant = false;
    if (Owns() && lower_devices_seen_ && config_.enabled) {
        switch (notice) {
            case ProtectionNotice::FrontStop:
                relevant = state_.front_latched;
                break;
            case ProtectionNotice::RearStop:
                relevant = state_.rear_latched;
                break;
            case ProtectionNotice::SensorFault:
                relevant = fault_latch_ && (state_.front_latched || state_.rear_latched);
                break;
            case ProtectionNotice::Unlocked:
                relevant = !state_.front_latched && !state_.rear_latched;
                break;
            case ProtectionNotice::UnlockUnsafe:
                relevant =
                    !cliff::can_release(config_.front, samples_[0], Now(), config_.stale_ms) ||
                    !cliff::can_release(config_.rear, samples_[1], Now(), config_.stale_ms);
                break;
            default:
                break;
        }
    }
    portEXIT_CRITICAL(&lock_);
    return relevant;
}

bool DirectCliffGuard::Filter(int throttle, int steer, unsigned& pwm_cap,
                              const char** block_reason) {
    int left = throttle + steer, right = throttle - steer;
    const int scale = std::max(1000, std::max(std::abs(left), std::abs(right)));
    left = left * 1000 / scale;
    right = right * 1000 / scale;
    portENTER_CRITICAL(&lock_);
    // Capture the exact input used by this decision; later polling can miss a short HIGH.
    const bool detected = gpio_get_level(BODY_PRESENT_GPIO);
    const bool owned = owned_.load();
    const bool available =
        owned && !detected && ready_ && config_.enabled && pending_.action == Action::None;
    const uint64_t now = Now();
    auto out = ApplyContinuousProtection(state_, config_, available, samples_[0], samples_[1], now,
                                         left, right);
    reason_ = out.reason;
    const bool allowed = available && out.left == left && out.right == right;
    const char* why = !owned                            ? "direct_ownership_unavailable"
                      : detected                        ? "c3_presence_high"
                      : !ready_                         ? "range_not_ready"
                      : !config_.enabled                ? "guard_configuration_invalid"
                      : pending_.action != Action::None ? "protection_operation_pending"
                                                        : BlockReason(out.reason);
    if (block_reason)
        *block_reason = allowed ? "none" : why;
    MotionBlock block;
    const bool record = (left || right) && !allowed;
    if (record) {
        block = {why,    last_motion_block_.count + 1, now,         detected,    owned,
                 ready_, int(pending_.action),         samples_[0], samples_[1], state_};
        last_motion_block_ = block;
    }
    if (config_.enabled && ready_ && pending_.action == Action::None) {
        if (fault_latch_ && !fault_announced_) {
            fault_announced_ = true;
            announced_directions_ = 3;
            notice_ = ProtectionNotice::SensorFault;
        } else if (!fault_latch_ && state_.front_latched && !(announced_directions_ & 1) &&
                   (!(left < 0 || right < 0) || !state_.rear_latched ||
                    (announced_directions_ & 2))) {
            announced_directions_ |= 1;
            notice_ = ProtectionNotice::FrontStop;
        } else if (!fault_latch_ && state_.rear_latched && !(announced_directions_ & 2)) {
            announced_directions_ |= 2;
            notice_ = ProtectionNotice::RearStop;
        }
    }
    portEXIT_CRITICAL(&lock_);
    if (record)
        ESP_LOGW(kTag,
                 "MOTION_BLOCK count=%u reason=%s detect14=%d owned=%d ready=%d pending=%d "
                 "front=%u/%d/age%lld rear=%u/%d/age%lld locks=%d/%d; request blocked, no "
                 "automatic retry",
                 block.count, block.reason, block.detected, block.owned, block.ready,
                 block.pending_action, block.front.mm, block.front.valid,
                 (long long)(now - block.front.time_ms), block.rear.mm, block.rear.valid,
                 (long long)(now - block.rear.time_ms), block.latches.front_latched,
                 block.latches.rear_latched);
    pwm_cap = available ? out.pwm_cap : 0;
    return allowed;
}

ProtectionNotice DirectCliffGuard::TakeNotice() {
    portENTER_CRITICAL(&lock_);
    const auto result = notice_;
    notice_ = ProtectionNotice::None;
    portEXIT_CRITICAL(&lock_);
    return result;
}

std::string DirectCliffGuard::MotionError() {
    const char* text;
    portENTER_CRITICAL(&lock_);
    if (std::strcmp(last_motion_block_.reason, "c3_presence_high") == 0)
        text = "C3在位检测瞬间为高，直控未执行；这不是跌落报警，连接状态稳定后需重新发移动指令";
    else if (std::strcmp(last_motion_block_.reason, "direct_ownership_unavailable") == 0)
        text = "直控权已交还，未执行运动；请查询当前连接状态，不要自动重试";
    else if (!lower_devices_seen_)
        text = "未检测到下体测距设备，上体可独立对话；不能驱动底盘，无需安全解锁";
    else if (!ready_)
        text = "测距尚未就绪或通信异常，正在恢复；轮子保持停止，请查询direct_cliff";
    else if (!config_.front.calibrated || !config_.rear.calibrated)
        text = "S3本机前后测距尚未标定，不能运动";
    else if (!config_.enabled)
        text = "S3防跌落保护未启用，不能运动";
    else if (state_.front_latched || state_.rear_latched)
        text =
            "前方或后方未检测到可靠桌面、或距离超过安全范围，已按跌落风险停车锁定；恢复安全后须明确"
            "确认安全并解锁";
    else if (reason_ == cliff::Reason::TurnBlocked)
        text = "防跌落保护模式暂不允许两轮反向的原地转向";
    else
        text = "未检测到可靠桌面、测距超时或保护操作处理中，已保持停车";
    portEXIT_CRITICAL(&lock_);
    return text;
}

void DirectCliffGuard::RecordFault(unsigned side, esp_err_t error) {
    portENTER_CRITICAL(&lock_);
    if (!Owns()) {
        portEXIT_CRITICAL(&lock_);
        return;
    }
    ready_ = false;
    error_ = last_fault_error_ = error;
    last_fault_side_ = int(side);
    last_fault_ms_ = Now();
    if (side < 2)
        ++measurement_errors_;
    if (!ShouldLatchRangeFault(lower_devices_seen_.load())) {
        samples_[0].valid = samples_[1].valid = false;
        count_[0] = count_[1] = 0;
        event_ = "no_lower_devices_seen_standalone_no_unlock_needed";
        portEXIT_CRITICAL(&lock_);
        ESP_LOGI(kTag,
                 "No lower range devices detected; standalone speech available, motion blocked");
        return;
    }
    // A transport fault after hardware detection stops both directions and requires an ack.
    state_.front_latched = state_.rear_latched = true;
    fault_latch_ = true;
    samples_[0].valid = samples_[1].valid = false;
    count_[0] = count_[1] = 0;
    event_ = "measurement_error_retrying_outputs_locked";
    if (config_.enabled && !fault_announced_) {
        notice_ = ProtectionNotice::SensorFault;
        announced_directions_ = 3;
        fault_announced_ = true;
    }
    portEXIT_CRITICAL(&lock_);
    ESP_LOGW(kTag, "FAULT side=%s error=%s; outputs blocked, retrying, explicit ack required",
             side == 0   ? "front"
             : side == 1 ? "rear"
                         : "initialization",
             esp_err_to_name(error));
}

bool DirectCliffGuard::QueueCommand(const std::string& command, bool stopped, std::string& error) {
    Command cmd;
    std::istringstream input(command);
    std::string action, extra;
    input >> action;
    if (action == "GUARD_CAL_FRONT")
        cmd.action = Action::Front;
    else if (action == "GUARD_CAL_REAR")
        cmd.action = Action::Rear;
    else if (action == "GUARD_ENABLE")
        cmd.action = Action::Enable;
    else if (action == "GUARD_DISABLE") {
        error = "防跌落保护为常开，不支持关闭；未标定或测距异常时保持停车";
        return false;
    } else if (action == "GUARD_ACK")
        cmd.action = Action::Ack;
    else if (action == "GUARD_TEST_FAULT1")
        cmd.action = Action::TestFault1;
    else if (action == "GUARD_TEST_FAULT3")
        cmd.action = Action::TestFault3;
    else if (action == "GUARD_SET") {
        int fs, rs, fp, rp, h, timeout, speed, slow;
        if (!(input >> fs >> rs >> fp >> rp >> h >> timeout >> speed >> slow) || fs < 1 || rs < 1 ||
            fp > 2000 || rp > 2000 || h < 0 || h > 500 || timeout < 100 || timeout > 2000 ||
            speed < 1 || speed > 100 || slow < 1 || slow > speed || fs >= fp || rs >= rp ||
            h >= fs || h >= rs) {
            error = "GUARD_SET 前减速 后减速 前停车 后停车 回差 超时ms 正常PWM% 减速PWM%";
            return false;
        }
        cmd.action = Action::Set;
        cmd.config = {false,
                      {false, 0, uint16_t(fs), uint16_t(fp), uint16_t(h)},
                      {false, 0, uint16_t(rs), uint16_t(rp), uint16_t(h)},
                      uint32_t(timeout),
                      uint16_t(speed * 10),
                      uint16_t(slow * 10)};
    }
    if (cmd.action == Action::None || (input >> extra)) {
        error = "未知防跌落操作或多余参数";
        return false;
    }
    portENTER_CRITICAL(&lock_);
    const bool ok = task_ && Owns() && ready_ && stopped && pending_.action == Action::None;
    if (ok) {
        cmd.epoch = epoch_;
        pending_ = cmd;
        event_ = "operation_queued_no_motion";
    }
    portEXIT_CRITICAL(&lock_);
    if (ok)
        ESP_LOGI(kTag, "COMMAND_QUEUED action=%d epoch=%u stopped=%d", int(cmd.action), cmd.epoch,
                 stopped);
    if (!ok)
        error = !lower_devices_seen_
                    ? "未检测到下体测距设备，上体可独立使用，无需安全解锁；底盘保持停止"
                    : "仅允许S3直控、双测距就绪且已停车时操作；C3在位请用手机保护设置";
    return ok;
}

void DirectCliffGuard::ProcessCommand() {
    portENTER_CRITICAL(&lock_);
    const auto cmd = pending_;
    auto next = config_;
    auto st = state_;
    const auto front = samples_[0], rear = samples_[1];
    bool ok = cmd.action != Action::None && cmd.epoch == epoch_ && Owns();
    if (ok && (cmd.action == Action::Front || cmd.action == Action::Rear)) {
        const unsigned side = cmd.action == Action::Front ? 0 : 1;
        unsigned sum = 0, low = 65535, high = 0;
        ok = count_[side] == 8;
        for (const auto& s : history_[side]) {
            if (!s.valid || s.time_ms > Now() || Now() - s.time_ms > 2000)
                ok = false;
            sum += s.mm;
            low = std::min(low, unsigned(s.mm));
            high = std::max(high, unsigned(s.mm));
        }
        ok = ok && high - low <= 8;
        if (ok) {
            auto& cfg = side == 0 ? next.front : next.rear;
            cfg.reference_mm = sum / 8;
            cfg.calibrated = true;
            next = ContinuousProtection(next);
        }
    } else if (ok && cmd.action == Action::Enable) {
        // Compatibility request: already enabled, never clear a latch.
        next = ContinuousProtection(next);
    } else if (ok && cmd.action == Action::Ack)
        ok = cliff::acknowledge(st, next, front, rear, Now(), true);
    else if (ok && cmd.action == Action::Set) {
        next.front.slow_delta_mm = cmd.config.front.slow_delta_mm;
        next.rear.slow_delta_mm = cmd.config.rear.slow_delta_mm;
        next.front.stop_delta_mm = cmd.config.front.stop_delta_mm;
        next.rear.stop_delta_mm = cmd.config.rear.stop_delta_mm;
        next.front.hysteresis_mm = next.rear.hysteresis_mm = cmd.config.front.hysteresis_mm;
        next.stale_ms = cmd.config.stale_ms;
        next.speed_limit = cmd.config.speed_limit;
        next.slow_limit = cmd.config.slow_limit;
        next = ContinuousProtection(next);
        ok = ValidStored(next);
    } else if (ok && (cmd.action == Action::TestFault1 || cmd.action == Action::TestFault3)) {
        // USB only, already stopped. Exercise the real recovery path without unplugging wires.
        inject_failures_ = cmd.action == Action::TestFault1 ? 1 : 3;
    }
    portEXIT_CRITICAL(&lock_);
    if (cmd.action == Action::None)
        return;
    if (ok &&
        (cmd.action == Action::Front || cmd.action == Action::Rear || cmd.action == Action::Set)) {
        nvs_handle_t n;
        ok = nvs_open("s3_cliff", NVS_READWRITE, &n) == ESP_OK;
        if (ok) {
            const Saved saved{kMagic, next};
            ok = nvs_set_blob(n, "cfg_v1", &saved, sizeof(saved)) == ESP_OK &&
                 nvs_commit(n) == ESP_OK;
            nvs_close(n);
        }
    }
    portENTER_CRITICAL(&lock_);
    ok = ok && cmd.epoch == epoch_ && Owns();
    // Only a successful explicit acknowledgement may clear direction latches. Never
    // overwrite live latches with a pre-NVS configuration snapshot.
    if (ok && cmd.action == Action::Ack)
        ok = cliff::acknowledge(state_, config_, samples_[0], samples_[1], Now(), true);
    if (ok) {
        config_ = ContinuousProtection(next);
        if (cmd.action == Action::Ack) {
            announced_directions_ = 0;
            fault_announced_ = false;
            fault_latch_ = false;
            notice_ =
                cmd.action == Action::Ack ? ProtectionNotice::Unlocked : ProtectionNotice::None;
        }
    } else if (cmd.action == Action::Ack && Owns()) {
        notice_ = ProtectionNotice::UnlockUnsafe;
    }
    if (cmd.action == Action::Ack) {
        ++ack_attempts_;
        if (ok)
            ++ack_successes_;
        last_ack_ms_ = Now();
        last_ack_ok_ = ok;
    }
    pending_ = {};
    event_ = ok ? "operation_success_no_motion" : "operation_failed_check_readings_and_calibration";
    portEXIT_CRITICAL(&lock_);
    ESP_LOGI(kTag, "OP action=%d ok=%d; no automatic motion", int(cmd.action), ok);
}

void DirectCliffGuard::Run() {
    bool session_active = false, recovering = false;
    unsigned consecutive_errors = 0, init_backoff_ms = 500;
    int64_t retry_at = 0, next_log = 0;
    for (;;) {
        if (!Owns()) {
            if (session_active) {
                ReleaseSensors();
                ESP_LOGI(kTag, "C3 owns range bus; S3 GPIO15/16/41/42 high impedance");
            }
            session_active = recovering = false;
            consecutive_errors = 0;
            init_backoff_ms = 500;
            retry_at = 0;
            vTaskDelay(pdMS_TO_TICKS(20));
            continue;
        }
        session_active = true;
        if (esp_timer_get_time() >= next_log) {
            cJSON* status = StatusJson();
            char* text = cJSON_PrintUnformatted(status);
            ESP_LOGI(kTag, "%s", text ? text : "{}");
            cJSON_free(text);
            cJSON_Delete(status);
            next_log = esp_timer_get_time() + 2000000;
        }
        if (esp_timer_get_time() < retry_at) {
            vTaskDelay(pdMS_TO_TICKS(20));
            continue;
        }
        if (!bus_ || !sensors_[0] || !sensors_[1]) {
            if (!InitSensors()) {
                if (!Owns()) {
                    ReleaseSensors();
                    continue;
                }
                portENTER_CRITICAL(&lock_);
                const auto error = error_;
                portEXIT_CRITICAL(&lock_);
                RecordFault(2, error);
                ReleaseSensors();
                recovering = true;
                retry_at = esp_timer_get_time() + int64_t(init_backoff_ms) * 1000;
                init_backoff_ms = std::min(5000U, init_backoff_ms * 2);
                continue;
            }
            init_backoff_ms = 500;
        }
        bool failed = false;
        for (unsigned i = 0; i < 2 && Owns(); ++i) {
            bool inject = false;
            portENTER_CRITICAL(&lock_);
            if (i == 0 && inject_failures_) {
                --inject_failures_;
                inject = true;
            }
            portEXIT_CRITICAL(&lock_);
            vl53l0x_data_t data{};
            const auto err = inject ? ESP_FAIL : vl53l0x_single_measure(sensors_[i], &data);
            if (err != ESP_OK) {
                RecordFault(i, err);
                failed = true;
            } else
                Sample(i, data.valid, data.distance_mm);
        }
        if (!Owns())
            continue;
        if (failed) {
            recovering = true;
            if (++consecutive_errors >= 3) {
                // Rebuild only after consecutive transport failures, never for normal no-target
                // readings.
                ReleaseSensors();
                consecutive_errors = 0;
                retry_at = esp_timer_get_time() + 500000;
                ESP_LOGW(kTag, "Three failed pairs; reinitializing after 500ms, latches retained");
            } else
                retry_at = esp_timer_get_time() + 100000;
            continue;
        }
        consecutive_errors = 0;
        bool recovered = false;
        portENTER_CRITICAL(&lock_);
        ready_ = true;
        error_ = ESP_OK;
        if (recovering && samples_[0].valid && samples_[1].valid) {
            recovering = false;
            recovered = true;
            ++recoveries_;
            event_ = "readings_recovered_confirm_safe_required";
        }
        portEXIT_CRITICAL(&lock_);
        if (recovered)
            ESP_LOGI(kTag,
                     "Readings recovered; protection configuration and direction latches retained");
        ProcessCommand();
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

cJSON* DirectCliffGuard::StatusJson() {
    portENTER_CRITICAL(&lock_);
    const auto c = config_;
    const auto st = state_;
    const auto f = samples_[0], r = samples_[1];
    const bool ready = ready_;
    const auto event = event_;
    const auto err = error_;
    const auto reason = reason_;
    const auto block = last_motion_block_;
    const unsigned ack_attempts = ack_attempts_, ack_successes = ack_successes_;
    const auto ack_ms = last_ack_ms_;
    const bool ack_ok = last_ack_ok_;
    const bool fault_latch = fault_latch_;
    const auto fault_error = last_fault_error_;
    const int fault_side = last_fault_side_;
    const auto fault_time = last_fault_ms_;
    const unsigned errors = measurement_errors_, inits = initialization_attempts_,
                   recoveries = recoveries_;
    portEXIT_CRITICAL(&lock_);
    cJSON* root = cJSON_CreateObject();
    if (!root)
        return nullptr;
    cJSON_AddStringToObject(root, "owner", Owns() ? "s3_direct" : "c3_or_waiting");
    cJSON_AddBoolToObject(root, "applies_to_current_path", Owns());
    cJSON_AddBoolToObject(root, "ready", ready);
    if (auto* item = cJSON_AddObjectToObject(root, "unlock_audit")) {
        cJSON_AddNumberToObject(item, "attempts", ack_attempts);
        cJSON_AddNumberToObject(item, "successes", ack_successes);
        cJSON_AddNumberToObject(item, "last_uptime_ms", ack_ms);
        if (ack_attempts)
            cJSON_AddBoolToObject(item, "last_success", ack_ok);
        else
            cJSON_AddNullToObject(item, "last_success");
    }
    if (auto* item = cJSON_AddObjectToObject(root, "last_motion_block")) {
        cJSON_AddStringToObject(item, "reason", block.reason);
        cJSON_AddNumberToObject(item, "count", block.count);
        cJSON_AddNumberToObject(item, "uptime_ms", block.time_ms);
        cJSON_AddNumberToObject(item, "age_ms", block.count ? Now() - block.time_ms : -1.0);
        cJSON_AddBoolToObject(item, "detect14", block.detected);
        cJSON_AddBoolToObject(item, "owned", block.owned);
        cJSON_AddBoolToObject(item, "ready", block.ready);
        cJSON_AddNumberToObject(item, "pending_action", block.pending_action);
        cJSON_AddNumberToObject(item, "front_mm", block.front.mm);
        cJSON_AddNumberToObject(item, "rear_mm", block.rear.mm);
        cJSON_AddBoolToObject(item, "front_valid", block.front.valid);
        cJSON_AddBoolToObject(item, "rear_valid", block.rear.valid);
        cJSON_AddBoolToObject(item, "front_latched", block.latches.front_latched);
        cJSON_AddBoolToObject(item, "rear_latched", block.latches.rear_latched);
    }
    cJSON_AddBoolToObject(root, "lower_devices_seen", lower_devices_seen_.load());
    cJSON_AddBoolToObject(root, "enabled", c.enabled);
    cJSON_AddStringToObject(root, "policy", "always_on; unlock clears latch only");
    cJSON_AddNumberToObject(root, "front_mm", f.mm);
    cJSON_AddNumberToObject(root, "rear_mm", r.mm);
    cJSON_AddBoolToObject(root, "front_valid", f.valid && Now() - f.time_ms <= c.stale_ms);
    cJSON_AddBoolToObject(root, "rear_valid", r.valid && Now() - r.time_ms <= c.stale_ms);
    cJSON_AddNumberToObject(root, "front_base_mm", c.front.reference_mm);
    cJSON_AddNumberToObject(root, "rear_base_mm", c.rear.reference_mm);
    cJSON_AddNumberToObject(root, "front_stop_distance_mm",
                            unsigned(c.front.reference_mm) + c.front.stop_delta_mm);
    cJSON_AddNumberToObject(root, "rear_stop_distance_mm",
                            unsigned(c.rear.reference_mm) + c.rear.stop_delta_mm);
    const auto now = Now();
    cJSON_AddStringToObject(root, "front_table_status",
                            TableSurfaceStatus(c.front, f, ready, now, c.stale_ms));
    cJSON_AddStringToObject(root, "rear_table_status",
                            TableSurfaceStatus(c.rear, r, ready, now, c.stale_ms));
    cJSON_AddStringToObject(root, "range_interpretation",
                            "距离超出标定安全范围，或没有可靠桌面回波，均按跌落风险立即停车锁定；"
                            "8190/8191等原始值在valid=false时不是实际测得八九米。"
                            "基准需按最终安装位置标定，读数恢复不自动解锁。");
    cJSON_AddBoolToObject(root, "front_calibrated", c.front.calibrated);
    cJSON_AddBoolToObject(root, "rear_calibrated", c.rear.calibrated);
    cJSON_AddBoolToObject(root, "front_latched", st.front_latched);
    cJSON_AddBoolToObject(root, "rear_latched", st.rear_latched);
    cJSON_AddStringToObject(root, "latch_reason",
                            !(st.front_latched || st.rear_latched) ? "none"
                            : fault_latch                          ? "measurement_error"
                                                                   : "range_limit_or_invalid");
    cJSON_AddNumberToObject(root, "front_slow_delta_mm", c.front.slow_delta_mm);
    cJSON_AddNumberToObject(root, "rear_slow_delta_mm", c.rear.slow_delta_mm);
    cJSON_AddNumberToObject(root, "front_stop_delta_mm", c.front.stop_delta_mm);
    cJSON_AddNumberToObject(root, "rear_stop_delta_mm", c.rear.stop_delta_mm);
    cJSON_AddNumberToObject(root, "hysteresis_mm", c.front.hysteresis_mm);
    cJSON_AddNumberToObject(root, "stale_ms", c.stale_ms);
    cJSON_AddNumberToObject(root, "speed_percent", c.speed_limit / 10);
    cJSON_AddNumberToObject(root, "slow_percent", c.slow_limit / 10);
    cJSON_AddNumberToObject(root, "reason_code", int(reason));
    cJSON_AddStringToObject(root, "event", event);
    cJSON_AddStringToObject(root, "last_error", esp_err_to_name(err));
    cJSON_AddStringToObject(root, "last_fault_error", esp_err_to_name(fault_error));
    cJSON_AddNumberToObject(root, "last_fault_side", fault_side);
    cJSON_AddNumberToObject(root, "last_fault_age_ms",
                            fault_time ? double(Now() - fault_time) : -1.0);
    cJSON_AddNumberToObject(root, "measurement_errors", errors);
    cJSON_AddNumberToObject(root, "initialization_attempts", inits);
    cJSON_AddNumberToObject(root, "recoveries", recoveries);
    cJSON_AddStringToObject(root, "parameters", "S3 local NVS; not automatically synced with C3");
    return root;
}
