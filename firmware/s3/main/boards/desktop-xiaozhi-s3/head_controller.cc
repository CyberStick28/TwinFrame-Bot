#include "head_controller.h"
#include <driver/ledc.h>
#include <esp_log.h>
#include <algorithm>
#include <cstdio>
#include <sstream>
#include "config.h"
#include "settings.h"

namespace {
constexpr char kTag[] = "Head";
constexpr ledc_channel_t kChannels[] = {LEDC_CHANNEL_0, LEDC_CHANNEL_1};
constexpr gpio_num_t kPins[] = {HEAD_YAW_GPIO, HEAD_PITCH_GPIO};
constexpr const char* kKeys[] = {"yaw", "pitch"};
constexpr int kPeriodUs = 20000;
constexpr int kDutySteps = 16384;
constexpr int kMinStepUs = 3;
constexpr int kMaxStepUs = 20;
}  // namespace

bool HeadController::Calibration::Valid() const {
    // Keep the existing absolute pulse bounds. The full 1300..1700 span was
    // physically checked one step at a time before accepting calibration.
    return low >= 1300 && high <= 1700 && low + 10 <= center && center + 10 <= high &&
           high - low <= 400;
}

HeadController::State HeadController::Snapshot() {
    portENTER_CRITICAL(&lock_);
    State copy = state_;
    portEXIT_CRITICAL(&lock_);
    return copy;
}

bool HeadController::Start() {
    ledc_timer_config_t timer = {};
    timer.speed_mode = LEDC_LOW_SPEED_MODE;
    timer.duty_resolution = LEDC_TIMER_14_BIT;
    timer.timer_num = LEDC_TIMER_2;
    timer.freq_hz = 50;
    timer.clk_cfg = LEDC_AUTO_CLK;
    if (ledc_timer_config(&timer) != ESP_OK)
        return false;
    for (int axis = 0; axis < 2; ++axis) {
        ledc_channel_config_t channel = {};
        channel.gpio_num = kPins[axis];
        channel.speed_mode = LEDC_LOW_SPEED_MODE;
        channel.channel = kChannels[axis];
        channel.timer_sel = LEDC_TIMER_2;
        channel.duty = 0;  // No startup movement, even with persisted calibration.
        if (ledc_channel_config(&channel) != ESP_OK) {
            Disable();
            return false;
        }
        Settings settings("head_v1");
        const std::string prefix = kKeys[axis];
        Calibration saved{settings.GetInt(prefix + "_lo"), settings.GetInt(prefix + "_ctr"),
                          settings.GetInt(prefix + "_hi")};
        if (saved.Valid())
            state_.calibration[axis] = saved;
    }
    {
        Settings settings("head_v1");
        const int saved = settings.GetInt("step_us", state_.step_us);
        if (saved >= kMinStepUs && saved <= kMaxStepUs)
            state_.step_us = saved;
    }
    queue_ = xQueueCreate(1, sizeof(Command));
    if (!queue_)
        return false;
    state_.ready = true;
    state_.event = "idle_pwm_off";
    if (xTaskCreate([](void* p) { static_cast<HeadController*>(p)->Run(); }, "head_motion", 4096,
                    this, 3, nullptr) != pdPASS) {
        state_.ready = false;
        vQueueDelete(queue_);
        queue_ = nullptr;
        return false;
    }
    if (xTaskCreate([](void* p) { static_cast<HeadController*>(p)->Console(); }, "head_usb", 4096,
                    this, 2, nullptr) != pdPASS)
        ESP_LOGW(kTag, "USB calibration console unavailable");
    ESP_LOGI(kTag, "MG90S yaw12 pitch13; 50Hz; startup PWM OFF; calibration via HEAD commands");
    return true;
}

bool HeadController::Submit(Command command, std::string& error) {
    command.epoch = epoch_.load();
    bool accepted = false;
    portENTER_CRITICAL(&lock_);
    if (state_.ready && !state_.busy && !stop_pending_.load()) {
        state_.busy = true;
        accepted = true;
    }
    portEXIT_CRITICAL(&lock_);
    if (!accepted) {
        error = "头部未就绪或正在动作，请稍后再试";
        return false;
    }
    if (xQueueSend(queue_, &command, 0) != pdTRUE) {
        portENTER_CRITICAL(&lock_);
        state_.busy = false;
        portEXIT_CRITICAL(&lock_);
        error = "头部队列已满";
        return false;
    }
    return true;
}

bool HeadController::QueueAction(int axis, int amplitude, int repeats, std::string& error) {
    if (axis < 0 || axis > 1 || amplitude < 10 || amplitude > 100 || repeats < 1 || repeats > 2) {
        error = "头部动作参数超出范围";
        return false;
    }
    if (!Snapshot().calibration[axis].Valid()) {
        error = "该舵机尚未完成本地机械限位标定，未执行动作";
        return false;
    }
    Command command{};
    command.kind = Command::Action;
    command.axis = axis;
    command.amplitude = amplitude;
    command.repeats = repeats;
    const bool accepted = Submit(command, error);
    if (accepted)
        ESP_LOGI(kTag, "ACTION axis=%s amplitude=%d repeats=%d step_us=%d frame_ms=20", kKeys[axis],
                 amplitude, repeats, Snapshot().step_us);
    return accepted;
}

void HeadController::Stop() {
    ++epoch_;
    stop_pending_.store(true);
}

bool HeadController::Write(int axis, int pulse) {
    if (axis < 0 || axis > 1 || pulse < 1300 || pulse > 1700)
        return false;
    const unsigned duty = (pulse * kDutySteps + kPeriodUs / 2) / kPeriodUs;
    esp_err_t err = ledc_set_duty(LEDC_LOW_SPEED_MODE, kChannels[axis], duty);
    if (err == ESP_OK)
        err = ledc_update_duty(LEDC_LOW_SPEED_MODE, kChannels[axis]);
    if (err != ESP_OK) {
        Disable();
        portENTER_CRITICAL(&lock_);
        state_.ready = false;
        state_.event = "pwm_error";
        portEXIT_CRITICAL(&lock_);
        ESP_LOGE(kTag, "PWM error: %s; head disabled", esp_err_to_name(err));
        return false;
    }
    portENTER_CRITICAL(&lock_);
    state_.pulse[axis] = pulse;
    portEXIT_CRITICAL(&lock_);
    return true;
}

void HeadController::Disable() {
    for (auto channel : kChannels)
        ledc_stop(LEDC_LOW_SPEED_MODE, channel, 0);
    portENTER_CRITICAL(&lock_);
    state_.pulse[0] = state_.pulse[1] = 0;
    portEXIT_CRITICAL(&lock_);
}

bool HeadController::Move(int axis, int target, unsigned epoch) {
    int current = Snapshot().pulse[axis];
    const int step = Snapshot().step_us;
    // Without an encoder the first actual position is unknown; initial center is explicit only.
    if (!current)
        current = Snapshot().calibration[axis].center;
    do {
        if (epoch != epoch_.load())
            return false;
        current += std::clamp(target - current, -step, step);
        if (!Write(axis, current))
            return false;
        vTaskDelay(pdMS_TO_TICKS(20));
    } while (current != target);
    return epoch == epoch_.load();
}

void HeadController::Run() {
    for (;;) {
        if (stop_pending_.exchange(false)) {
            Disable();
            portENTER_CRITICAL(&lock_);
            state_.event = "stopped_pwm_off";
            portEXIT_CRITICAL(&lock_);
        }
        Command cmd{};
        if (xQueueReceive(queue_, &cmd, pdMS_TO_TICKS(20)) != pdTRUE)
            continue;
        bool done = cmd.epoch == epoch_.load();
        if (done && cmd.kind == Command::Speed) {
            // Local adjustment persists speed only and never energizes a servo.
            done = cmd.amplitude >= kMinStepUs && cmd.amplitude <= kMaxStepUs;
            if (done) {
                Settings settings("head_v1", true);
                settings.SetInt("step_us", cmd.amplitude);
                portENTER_CRITICAL(&lock_);
                state_.step_us = cmd.amplitude;
                portEXIT_CRITICAL(&lock_);
                ESP_LOGI(kTag, "SPEED saved step_us=%d frame_ms=20; no motion", cmd.amplitude);
            }
        } else if (done && cmd.kind == Command::Calibrate) {
            // CAL stores limits only; never energizes a servo.
            Settings settings("head_v1", true);
            std::string prefix = kKeys[cmd.axis];
            settings.SetInt(prefix + "_lo", cmd.calibration.low);
            settings.SetInt(prefix + "_ctr", cmd.calibration.center);
            settings.SetInt(prefix + "_hi", cmd.calibration.high);
            portENTER_CRITICAL(&lock_);
            state_.calibration[cmd.axis] = cmd.calibration;
            portEXIT_CRITICAL(&lock_);
        } else if (done && cmd.kind == Command::Probe) {
            done = Write(cmd.axis, cmd.amplitude);
            for (int i = 0; done && i < 30; ++i) {
                vTaskDelay(pdMS_TO_TICKS(20));
                done = cmd.epoch == epoch_.load();
            }
            Disable();  // One local test pulse train, 600 ms maximum, then release both axes.
        } else if (done) {
            const Calibration c = Snapshot().calibration[cmd.axis];
            done = c.Valid() && Move(cmd.axis, c.center, cmd.epoch);
            for (int i = 0; done && i < cmd.repeats; ++i) {
                const int high = c.center + (c.high - c.center) * cmd.amplitude / 100;
                const int low = c.center - (c.center - c.low) * cmd.amplitude / 100;
                done = Move(cmd.axis, high, cmd.epoch) && Move(cmd.axis, low, cmd.epoch) &&
                       Move(cmd.axis, c.center, cmd.epoch);
            }
        }
        if (!done)
            Disable();
        portENTER_CRITICAL(&lock_);
        state_.busy = false;
        if (state_.ready)
            state_.event = done ? "completed_command_not_position_feedback" : "cancelled_pwm_off";
        portEXIT_CRITICAL(&lock_);
        ESP_LOGI(kTag, "%s axis=%s kind=%d", done ? "DONE" : "CANCELLED", kKeys[cmd.axis],
                 int(cmd.kind));
    }
}

void HeadController::Parse(const char* line) {
    std::istringstream input(line);
    std::string head, action, axis_name, extra;
    input >> head >> action;
    if (head == "BOARD" && action == "STATUS" && !(input >> extra) && diagnostics_) {
        cJSON* status = diagnostics_();
        char* text = cJSON_PrintUnformatted(status);
        ESP_LOGI("BoardDiag", "%s", text ? text : "{}");
        cJSON_free(text);
        cJSON_Delete(status);
        return;
    }
    if (head != "HEAD") {
        if (head == "BOARD" && board_command_) {
            while (input >> extra)
                action += " " + extra;
            ESP_LOGI("BoardCommand", "%s", board_command_(action).c_str());
        }
        return;
    }
    if ((action == "STOP" || action == "STATUS") && !(input >> extra)) {
        if (action == "STOP")
            Stop();
        cJSON* status = StatusJson();
        char* json = cJSON_PrintUnformatted(status);
        ESP_LOGI(kTag, "%s", json ? json : "{}");
        cJSON_free(json);
        cJSON_Delete(status);
        return;
    }
    if ((action == "NOD" || action == "SHAKE") && !(input >> extra)) {
        std::string error;
        if (QueueAction(action == "NOD" ? 1 : 0, 100, 1, error))
            ESP_LOGI(kTag, "QUEUED local %s", action.c_str());
        else
            ESP_LOGW(kTag, "%s", error.c_str());
        return;
    }
    if (action == "SPEED") {
        Command speed{};
        speed.kind = Command::Speed;
        std::string error;
        if (!(input >> speed.amplitude) || (input >> extra) || speed.amplitude < kMinStepUs ||
            speed.amplitude > kMaxStepUs)
            error = "HEAD SPEED 3..20 (pulse step per 20ms, no motion)";
        else if (Submit(speed, error)) {
            ESP_LOGI(kTag, "QUEUED local SPEED");
            return;
        }
        ESP_LOGW(kTag, "%s", error.c_str());
        return;
    }
    input >> axis_name;
    const int axis = axis_name == "yaw" ? 0 : axis_name == "pitch" ? 1 : -1;
    Command cmd{};
    cmd.axis = axis;
    bool valid = axis >= 0;
    if (action == "PROBE") {
        cmd.kind = Command::Probe;
        valid =
            valid && bool(input >> cmd.amplitude) && cmd.amplitude >= 1300 && cmd.amplitude <= 1700;
    } else if (action == "CAL") {
        cmd.kind = Command::Calibrate;
        valid =
            valid &&
            bool(input >> cmd.calibration.low >> cmd.calibration.center >> cmd.calibration.high) &&
            cmd.calibration.Valid();
    } else {
        valid = false;
    }
    if (input >> extra)
        valid = false;
    std::string error;
    if (!valid)
        error =
            "HEAD PROBE yaw|pitch 1300..1700 / HEAD CAL yaw|pitch low center high / HEAD "
            "STOP|STATUS";
    else if (Submit(cmd, error)) {
        ESP_LOGI(kTag, "QUEUED local %s %s", action.c_str(), axis_name.c_str());
        return;
    }
    ESP_LOGW(kTag, "%s", error.c_str());
}

void HeadController::Console() {
    char line[96];
    size_t length = 0;
    bool overflow = false;
    for (;;) {
        const int ch = std::getchar();
        if (ch == EOF) {
            clearerr(stdin);
            vTaskDelay(pdMS_TO_TICKS(20));
            continue;
        }
        if (ch == '\r' || ch == '\n') {
            if (!overflow && length) {
                line[length] = '\0';
                Parse(line);
            }
            length = 0;
            overflow = false;
        } else if (ch >= 32 && ch < 127) {
            if (length + 1 < sizeof(line))
                line[length++] = char(ch);
            else
                overflow = true;
        } else {
            overflow = true;
        }
    }
}

cJSON* HeadController::StatusJson() {
    const State s = Snapshot();
    cJSON* root = cJSON_CreateObject();
    if (!root)
        return nullptr;
    cJSON_AddBoolToObject(root, "ready", s.ready);
    cJSON_AddBoolToObject(root, "busy", s.busy);
    cJSON_AddNumberToObject(root, "step_us", s.step_us);
    cJSON_AddNumberToObject(root, "frame_ms", 20);
    cJSON_AddStringToObject(root, "event", s.event);
    cJSON_AddStringToObject(root, "feedback", "command_only_no_position_sensor");
    for (int axis = 0; axis < 2; ++axis) {
        cJSON* item = cJSON_AddObjectToObject(root, kKeys[axis]);
        cJSON_AddNumberToObject(item, "gpio", kPins[axis]);
        cJSON_AddBoolToObject(item, "calibrated", s.calibration[axis].Valid());
        cJSON_AddNumberToObject(item, "command_pulse_us", s.pulse[axis]);
        cJSON_AddNumberToObject(item, "low_us", s.calibration[axis].low);
        cJSON_AddNumberToObject(item, "center_us", s.calibration[axis].center);
        cJSON_AddNumberToObject(item, "high_us", s.calibration[axis].high);
    }
    return root;
}
