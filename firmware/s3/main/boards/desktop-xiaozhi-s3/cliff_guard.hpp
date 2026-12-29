#pragma once
#include <stdint.h>

namespace cliff {
struct SideConfig {
    bool calibrated = false;
    uint16_t reference_mm = 0;
    uint16_t slow_delta_mm = 0;
    uint16_t stop_delta_mm = 0;
    uint16_t hysteresis_mm = 0;
};
struct Config {
    bool enabled = false;
    SideConfig front{}, rear{};
    uint32_t stale_ms = 0;
    uint16_t speed_limit = 0;  // 0..1000, applied to physical PWM by the adapter.
    uint16_t slow_limit = 0;
};
struct Sample {
    bool valid;
    uint16_t mm;
    uint64_t time_ms;
};
enum class Level { Safe, Slow, Stop };
enum class Reason {
    Disabled,
    Uncalibrated,
    Clear,
    Slow,
    Edge,
    Invalid,
    Stale,
    Latched,
    TurnBlocked
};
struct Reading {
    Level level;
    Reason reason;
};
struct State {
    bool front_latched = false, rear_latched = false;
};
struct Output {
    int left, right;
    uint16_t pwm_cap;
    Reason reason;
    bool protected_mode;
};

constexpr bool valid_side(SideConfig s) {
    return s.calibrated && s.reference_mm > 0 && s.slow_delta_mm > 0 &&
           s.stop_delta_mm > s.slow_delta_mm && s.hysteresis_mm < s.slow_delta_mm;
}
constexpr bool valid_config(Config c) {
    return valid_side(c.front) && valid_side(c.rear) && c.stale_ms > 0 && c.speed_limit > 0 &&
           c.speed_limit <= 1000 && c.slow_limit > 0 && c.slow_limit <= c.speed_limit;
}
constexpr Reading assess(SideConfig c, Sample s, uint64_t now, uint32_t stale) {
    if (!s.valid || s.mm == 0)
        return {Level::Stop, Reason::Invalid};
    if (s.time_ms > now || now - s.time_ms > stale)
        return {Level::Stop, Reason::Stale};
    if (uint32_t(s.mm) >= uint32_t(c.reference_mm) + c.stop_delta_mm)
        return {Level::Stop, Reason::Edge};
    if (uint32_t(s.mm) >= uint32_t(c.reference_mm) + c.slow_delta_mm)
        return {Level::Slow, Reason::Slow};
    return {Level::Safe, Reason::Clear};
}
constexpr bool can_release(SideConfig c, Sample s, uint64_t now, uint32_t stale) {
    return assess(c, s, now, stale).level == Level::Safe &&
           uint32_t(s.mm) <= uint32_t(c.reference_mm) + c.slow_delta_mm - c.hysteresis_mm;
}
// Explicit operator acknowledgement only. Call with actual stopped outputs,
// and discard the previous drive request before accepting any new command.
constexpr bool acknowledge(State& st, Config c, Sample f, Sample r, uint64_t now, bool stopped) {
    if (!stopped || !valid_config(c) || !can_release(c.front, f, now, c.stale_ms) ||
        !can_release(c.rear, r, now, c.stale_ms))
        return false;
    st = {};
    return true;
}
constexpr Output apply(State& st, Config c, Sample f, Sample r, uint64_t now, int left, int right) {
    if (!c.enabled)
        return {left, right, 1000, Reason::Disabled, false};
    if (!valid_config(c))
        return {0, 0, 0, Reason::Uncalibrated, true};
    const auto a = assess(c.front, f, now, c.stale_ms);
    const auto b = assess(c.rear, r, now, c.stale_ms);
    if (a.level == Level::Stop)
        st.front_latched = true;
    if (b.level == Level::Stop)
        st.rear_latched = true;
    // Two centreline sensors do not cover a sideways sweep. Until vehicle
    // geometry is validated, protected mode rejects counter-rotating wheels.
    if ((left > 0 && right < 0) || (left < 0 && right > 0))
        return {0, 0, 0, Reason::TurnBlocked, true};
    const bool forward = left > 0 || right > 0;
    const bool backward = left < 0 || right < 0;
    if ((forward && st.front_latched) || (backward && st.rear_latched)) {
        const auto reading = forward ? a : b;
        return {0, 0, 0, reading.level == Level::Stop ? reading.reason : Reason::Latched, true};
    }
    const bool slow = (forward && a.level == Level::Slow) || (backward && b.level == Level::Slow);
    return {left, right, slow ? c.slow_limit : c.speed_limit, slow ? Reason::Slow : Reason::Clear,
            true};
}
}  // namespace cliff
