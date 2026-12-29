#include "direct_motor.h"
#include <driver/gpio.h>
#include <driver/ledc.h>
#include <esp_log.h>
#include "config.h"

namespace {
constexpr char kTag[] = "DirectMotor";
constexpr gpio_num_t kPins[] = {GPIO_NUM_4, GPIO_NUM_5, GPIO_NUM_6, GPIO_NUM_7};
constexpr uint64_t kMask = (1ULL << 4) | (1ULL << 5) | (1ULL << 6) | (1ULL << 7);
constexpr int kRampMs = 50;
constexpr int64_t kDirectionGuardUs = 30000;
constexpr int64_t kSettledSampleUs = 120000;
ledc_channel_t Channel(int input) { return static_cast<ledc_channel_t>(input + 2); }
bool MotorCall(esp_err_t result, const char* operation, int input) {
    if (result == ESP_OK)
        return true;
    ESP_LOGE(kTag, "%s IN%d/channel%d failed: %s", operation, input + 1, int(Channel(input)),
             esp_err_to_name(result));
    return false;
}
bool Moving(const MotorPwmPlan& plan) { return plan[0] || plan[1] || plan[2] || plan[3]; }
int Percent(const MotorPwmPlan& plan, int wheel) {
    const int signed_duty = int(plan[MotorInput(wheel, 1)]) - int(plan[MotorInput(wheel, -1)]);
    return signed_duty * 100 / 1023;
}
}  // namespace

bool DirectMotor::Acquire() {
    if (gpio_get_level(BODY_PRESENT_GPIO))
        return false;
    Release();
    ledc_timer_config_t timer = {};
    timer.speed_mode = LEDC_LOW_SPEED_MODE;
    timer.timer_num = LEDC_TIMER_0;
    timer.duty_resolution = LEDC_TIMER_10_BIT;
    timer.freq_hz = 20000;
    timer.clk_cfg = LEDC_AUTO_CLK;
    if (ledc_timer_config(&timer) != ESP_OK)
        return false;
    for (auto pin : kPins)
        gpio_set_level(pin, 0);
    gpio_config_t pins = {};
    pins.pin_bit_mask = kMask;
    pins.mode = GPIO_MODE_INPUT_OUTPUT;
    pins.pull_down_en = GPIO_PULLDOWN_ENABLE;
    if (gpio_config(&pins) != ESP_OK) {
        Release();
        return false;
    }
    for (int input = 0; input < 4; ++input) {
        if (gpio_get_level(BODY_PRESENT_GPIO)) {
            Release();
            return false;
        }
        ledc_channel_config_t channel = {};
        channel.gpio_num = kPins[input];
        channel.speed_mode = LEDC_LOW_SPEED_MODE;
        channel.channel = Channel(input);
        channel.timer_sel = LEDC_TIMER_0;
        channel.duty = 0;
        if (ledc_channel_config(&channel) != ESP_OK) {
            Release();
            return false;
        }
        configured_channels_ |= 1U << input;
        if (gpio_input_enable(kPins[input]) != ESP_OK) {
            Release();
            return false;
        }
    }
    // The working reference firmware uses 20kHz/10bit LEDC with a 50ms fade.
    // Keep our head's existing channels 0/1; motor inputs use channels 2..5.
    const esp_err_t installed = ledc_fade_func_install(0);
    if (installed != ESP_OK && installed != ESP_ERR_INVALID_STATE) {
        ESP_LOGE(kTag, "Fade service unavailable: %s", esp_err_to_name(installed));
        Release();
        return false;
    }
    fade_ready_ = true;
    acquired_ = true;
    if (!ZeroOutputs()) {
        Release();
        return false;
    }
    ESP_LOGI(kTag,
             "reference_v2 ready: GPIO4/5/6/7 -> IN1/2/3/4; channels2..5 timer0; "
             "20000Hz/10bit/ramp50ms; all zero, no automatic motion");
    return true;
}

bool DirectMotor::ZeroOutputs() {
    bool ok = true;
    // Cancel EVERY asynchronous fade before writing zeros. No delayed cleanup
    // task exists that could later overwrite a newer command.
    for (int input = 0; input < 4; ++input) {
        if (!(configured_channels_ & (1U << input)))
            continue;
        if (fade_ready_ &&
            !MotorCall(ledc_fade_stop(LEDC_LOW_SPEED_MODE, Channel(input)), "fade_stop", input))
            ok = false;
    }
    for (int input = 0; input < 4; ++input) {
        if (!(configured_channels_ & (1U << input)))
            continue;
        if (!MotorCall(ledc_set_duty(LEDC_LOW_SPEED_MODE, Channel(input), 0), "set_zero", input) ||
            !MotorCall(ledc_update_duty(LEDC_LOW_SPEED_MODE, Channel(input)), "update_zero", input))
            ok = false;
    }
    applied_ = false;
    sample_due_ = 0;
    left_percent_ = right_percent_ = 0;
    return ok;
}

void DirectMotor::Release() {
    if (configured_channels_) {
        ZeroOutputs();
        for (int input = 0; input < 4; ++input)
            if (configured_channels_ & (1U << input))
                ledc_stop(LEDC_LOW_SPEED_MODE, Channel(input), 0);
    }
    gpio_config_t pins = {};
    pins.pin_bit_mask = kMask;
    pins.mode = GPIO_MODE_INPUT;
    gpio_config(&pins);
    acquired_ = false;
    configured_channels_ = 0;
    requested_ = {};
    previous_intent_ = ~0U;
    guard_until_ = 0;
    gpio_probe_ = false;
    probe_mask_ = 0;
    probe_sample_due_ = 0;
    left_percent_ = right_percent_ = 0;
}

bool DirectMotor::ApplyRequested() {
    if (!MotorPlanSafe(requested_) || !ZeroOutputs())
        return false;
    // All four inputs have been explicitly zeroed. Both active channels start
    // in this worker tick; inactive channels stay at zero throughout the fade.
    for (int input = 0; input < 4; ++input) {
        if (!requested_[input])
            continue;
        if (ledc_set_fade_with_time(LEDC_LOW_SPEED_MODE, Channel(input), requested_[input],
                                    kRampMs) != ESP_OK ||
            ledc_fade_start(LEDC_LOW_SPEED_MODE, Channel(input), LEDC_FADE_NO_WAIT) != ESP_OK)
            return false;
    }
    applied_ = true;
    left_percent_ = Percent(requested_, 0);
    right_percent_ = Percent(requested_, 1);
    ESP_LOGI(kTag, "reference_v2 PWM IN1/2/3/4=%lu/%lu/%lu/%lu ramp=50ms intent=%u",
             static_cast<unsigned long>(requested_[0]), static_cast<unsigned long>(requested_[1]),
             static_cast<unsigned long>(requested_[2]), static_cast<unsigned long>(requested_[3]),
             previous_intent_);
    return true;
}

bool DirectMotor::Update(int throttle, int steer, unsigned intent, int64_t now, unsigned pwm_cap) {
    if (gpio_probe_) {
        Release();
        if (!Acquire())
            return false;
    }
    if (!acquired_ || gpio_get_level(BODY_PRESENT_GPIO)) {
        last_failure_ = acquired_ ? "presence_high_during_update" : "motor_not_acquired";
        ESP_LOGE(kTag, "Output disabled: %s", last_failure_);
        Release();
        return false;
    }
    const auto desired = LimitMotorPwmPlan(MakeMotorPwmPlan(throttle, steer), pwm_cap);
    if (intent != previous_intent_ || desired != requested_) {
        if (!ZeroOutputs()) {
            last_failure_ = "zero_outputs_failed";
            ESP_LOGE(kTag, "Output disabled: %s", last_failure_);
            Release();
            return false;
        }
        requested_ = desired;
        previous_intent_ = intent;
        guard_until_ = now + kDirectionGuardUs;
        ESP_LOGI(kTag, "reference_v2 command throttle=%d steer=%d intent=%u guard=30ms", throttle,
                 steer, intent);
    }
    // Normal stop, deadline, emergency and network loss all land here at once;
    // never fade a safety stop or allow an old fade to restart the motor.
    if (!Moving(requested_))
        return true;
    if (now < guard_until_)
        return true;
    if (!applied_) {
        if (!ApplyRequested()) {
            last_failure_ = "apply_pwm_failed";
            ESP_LOGE(kTag, "Output disabled: %s", last_failure_);
            Release();
            return false;
        }
        sample_due_ = now + kSettledSampleUs;
    }
    if (sample_due_ && now >= sample_due_) {
        last_pad_bits_ = 0;
        for (int input = 0; input < 4; ++input)
            last_pad_bits_ |= unsigned(gpio_get_level(kPins[input])) << input;
        last_sample_us_ = now;
        sample_due_ = 0;
        ESP_LOGI(kTag,
                 "reference_v2 peripheral duty IN1/2/3/4=%lu/%lu/%lu/%lu "
                 "(not mechanical feedback)",
                 static_cast<unsigned long>(ledc_get_duty(LEDC_LOW_SPEED_MODE, Channel(0))),
                 static_cast<unsigned long>(ledc_get_duty(LEDC_LOW_SPEED_MODE, Channel(1))),
                 static_cast<unsigned long>(ledc_get_duty(LEDC_LOW_SPEED_MODE, Channel(2))),
                 static_cast<unsigned long>(ledc_get_duty(LEDC_LOW_SPEED_MODE, Channel(3))));
    }
    return true;
}

bool DirectMotor::ProbeGpio(int pin, unsigned intent, int64_t now) {
    if (pin < 4 || pin > 7)
        return false;
    return ProbePattern(1U << (pin - 4), intent, now);
}

bool DirectMotor::ProbePair(bool forward, unsigned intent, int64_t now) {
    return ProbePattern(MotorPairPattern(forward), intent, now);
}

bool DirectMotor::ProbePattern(unsigned mask, unsigned intent, int64_t now) {
    if (!mask || (mask & ~15U) || !acquired_ || gpio_get_level(BODY_PRESENT_GPIO)) {
        Release();
        return false;
    }
    if (!gpio_probe_ || probe_mask_ != mask || probe_intent_ != intent) {
        if (!ZeroOutputs()) {
            Release();
            return false;
        }
        for (int input = 0; input < 4; ++input)
            ledc_stop(LEDC_LOW_SPEED_MODE, Channel(input), 0);
        for (auto pin : kPins)
            gpio_set_level(pin, 0);
        gpio_config_t outputs = {};
        outputs.pin_bit_mask = kMask;
        outputs.mode = GPIO_MODE_INPUT_OUTPUT;
        outputs.pull_down_en = GPIO_PULLDOWN_ENABLE;
        if (gpio_config(&outputs) != ESP_OK) {
            Release();
            return false;
        }
        for (int input = 0; input < 4; ++input)
            if (gpio_set_level(kPins[input], (mask >> input) & 1) != ESP_OK) {
                Release();
                return false;
            }
        gpio_probe_ = true;
        probe_mask_ = mask;
        probe_intent_ = intent;
        probe_sample_due_ = now + 2000;
        ESP_LOGI(kTag, "GPIO-ONLY requested mask=%u; all four motor pins OUTPUT", mask);
    }
    if (probe_sample_due_ && now >= probe_sample_due_) {
        last_pad_bits_ = 0;
        for (int input = 0; input < 4; ++input)
            last_pad_bits_ |= unsigned(gpio_get_level(kPins[input])) << input;
        last_sample_us_ = now;
        probe_sample_due_ = 0;
        ESP_LOGI(kTag, "GPIO-ONLY settled requested=%u mask=%u GPIO4/5/6/7=%u/%u/%u/%u", mask,
                 last_pad_bits_, last_pad_bits_ & 1, (last_pad_bits_ >> 1) & 1,
                 (last_pad_bits_ >> 2) & 1, (last_pad_bits_ >> 3) & 1);
        if (last_pad_bits_ != mask) {
            Release();
            return false;
        }
    }
    return true;
}
