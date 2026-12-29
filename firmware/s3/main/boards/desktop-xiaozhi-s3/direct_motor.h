#pragma once
#include <array>
#include <cstdint>
#include "motor_pin_map.h"

// One chassis worker owns all four channels. Head: channels 0/1, timer 2.
class DirectMotor {
public:
    bool Acquire();
    const char* LastFailure() const { return last_failure_; }
    void Release();
    bool Update(int throttle, int steer, unsigned intent, int64_t now, unsigned pwm_cap = 1000);
    bool ProbeGpio(int pin, unsigned intent, int64_t now);
    bool ProbePair(bool forward, unsigned intent, int64_t now);
    int LeftPercent() const { return left_percent_; }
    int RightPercent() const { return right_percent_; }
    // Retained status-field compatibility: these are pad samples, not wheel feedback.
    unsigned LastBoostPadBits() const { return last_pad_bits_; }
    int64_t LastBoostSampleUs() const { return last_sample_us_; }

private:
    const char* last_failure_ = "none";
    bool acquired_ = false;
    bool fade_ready_ = false;
    unsigned configured_channels_ = 0;
    MotorPwmPlan requested_{};
    bool applied_ = false;
    unsigned previous_intent_ = ~0U;
    int64_t guard_until_ = 0;
    int64_t sample_due_ = 0;
    unsigned last_pad_bits_ = 0;
    int64_t last_sample_us_ = 0;
    int left_percent_ = 0, right_percent_ = 0;
    bool gpio_probe_ = false;
    unsigned probe_mask_ = 0, probe_intent_ = 0;
    int64_t probe_sample_due_ = 0;
    bool ZeroOutputs();
    bool ApplyRequested();
    bool ProbePattern(unsigned mask, unsigned intent, int64_t now);
};
