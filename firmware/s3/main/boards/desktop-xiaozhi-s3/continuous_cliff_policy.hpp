#pragma once
#include "cliff_guard.hpp"
// Mandatory board lifecycle policy, including old disabled NVS.
constexpr cliff::Config ContinuousProtection(cliff::Config config) {
    config.enabled = true;
    return config;
}
// Wait for real samples without manufacturing a stale-sample startup latch.
// Actual faults latch in RecordFault; ready samples use the normal guard core.
constexpr cliff::Output ApplyContinuousProtection(cliff::State& state, cliff::Config config,
                                                  bool available, cliff::Sample front,
                                                  cliff::Sample rear, uint64_t now, int left,
                                                  int right) {
    config = ContinuousProtection(config);
    if (!available)
        return {0, 0, 0, cliff::Reason::Invalid, true};
    return cliff::apply(state, config, front, rear, now, left, right);
}

// No range hardware has ever been detected this boot: remain stopped, without a fault alarm.
// Previously detected hardware becoming unavailable is a real protection fault.
constexpr bool ShouldLatchRangeFault(bool lower_devices_seen) { return lower_devices_seen; }
static_assert(!ShouldLatchRangeFault(false));
static_assert(ShouldLatchRangeFault(true));

// Safety lifecycle regression: no-return also locks while stationary; fresh readings,
// temporary loss of ownership, and a moving acknowledgement never unlock the wheels.
constexpr bool ContinuousProtectionLifecycleTest() {
    const cliff::Config config{true, {true, 40, 20, 50, 5}, {true, 170, 20, 50, 5}, 500, 650, 450};
    const cliff::Sample front{true, 40, 1000}, rear{true, 170, 1000};
    cliff::State state{};
    ApplyContinuousProtection(state, config, true, front, {false, 8190, 1000}, 1000, 0, 0);
    if (!state.rear_latched)
        return false;
    const auto blocked =
        ApplyContinuousProtection(state, config, true, front, rear, 1000, -300, -300);
    if (blocked.left || blocked.right || !state.rear_latched)
        return false;
    ApplyContinuousProtection(state, config, false, front, rear, 1000, 0, 0);
    if (!state.rear_latched || cliff::acknowledge(state, config, front, rear, 1000, false))
        return false;
    return state.rear_latched && cliff::acknowledge(state, config, front, rear, 1000, true) &&
           !state.front_latched && !state.rear_latched;
}
static_assert(ContinuousProtectionLifecycleTest());
