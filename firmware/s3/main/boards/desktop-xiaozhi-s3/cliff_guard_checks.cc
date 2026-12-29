#include "cliff_guard.hpp"
#include "continuous_cliff_policy.hpp"
using namespace cliff;
// Synthetic numbers test boundary behaviour; they are NOT vehicle defaults.
constexpr Config cfg{true, {true, 100, 20, 50, 5}, {true, 80, 20, 50, 5}, 200, 400, 200};
constexpr Sample front{true, 100, 1000}, rear{true, 80, 1000};
constexpr bool checks() {
    State st{};
    if (!valid_config(cfg))
        return false;
    auto x = apply(st, cfg, front, rear, 1000, 500, 500);
    if (x.left != 500 || x.pwm_cap != 400)
        return false;
    x = apply(st, cfg, {true, 120, 1000}, rear, 1000, 500, 500);
    if (x.pwm_cap != 200 || x.reason != Reason::Slow)
        return false;
    x = apply(st, cfg, {true, 150, 1000}, rear, 1000, 500, 500);
    if (x.left || x.right || !st.front_latched)
        return false;
    x = apply(st, cfg, front, rear, 1000, 500, 500);
    if (x.left || x.reason != Reason::Latched)
        return false;
    x = apply(st, cfg, front, rear, 1000, -500, -500);
    if (x.left != -500)
        return false;  // retreat only toward measured safe side
    if (acknowledge(st, cfg, front, rear, 1000, false))
        return false;
    if (acknowledge(st, cfg, {true, 118, 1000}, rear, 1000, true))
        return false;
    if (!acknowledge(st, cfg, front, rear, 1000, true))
        return false;
    x = apply(st, cfg, front, {false, 8190, 1000}, 1000, -500, -500);
    if (x.left || x.reason != Reason::Invalid)
        return false;
    st = {};
    x = apply(st, cfg, {true, 100, 799}, rear, 1000, 500, 500);
    if (x.left || x.reason != Reason::Stale)
        return false;
    st = {};
    x = apply(st, cfg, {true, 100, 1001}, rear, 1000, 500, 500);
    if (x.left || x.reason != Reason::Stale)
        return false;
    st = {};
    x = apply(st, cfg, {true, 100, 800}, rear, 1000, 500, 500);
    if (x.left != 500)
        return false;  // exact expiry boundary
    x = apply(st, cfg, front, rear, 1000, 500, -500);
    if (x.left || x.right || x.reason != Reason::TurnBlocked)
        return false;
    Config missing = cfg;
    missing.rear.calibrated = false;
    x = apply(st, missing, front, rear, 1000, 500, 500);
    if (x.left || x.reason != Reason::Uncalibrated)
        return false;
    Config disabled{};
    x = apply(st, disabled, front, rear, 1000, 500, 500);
    if (x.left != 500 || x.protected_mode || x.reason != Reason::Disabled)
        return false;
    Config bad = cfg;
    bad.front.stop_delta_mm = bad.front.slow_delta_mm;
    if (valid_config(bad))
        return false;
    bad = cfg;
    bad.speed_limit = 1001;
    if (valid_config(bad))
        return false;
    return true;
}
static_assert(checks(), "Cliff guard boundary/invalid/stale/latch/retreat checks failed");

constexpr bool continuous_checks() {
    Config saved_disabled = cfg;
    saved_disabled.enabled = false;
    const auto automatic = ContinuousProtection(saved_disabled);
    if (!automatic.enabled || automatic.front.reference_mm != cfg.front.reference_mm)
        return false;
    State st{};
    auto x = ApplyContinuousProtection(st, saved_disabled, false, {}, {}, 1000, 500, 500);
    if (x.left || x.right || !x.protected_mode || st.front_latched || st.rear_latched)
        return false;
    x = ApplyContinuousProtection(st, automatic, true, front, {true, 130, 1000}, 1000, -500, -500);
    if (x.left || !st.rear_latched)
        return false;
    x = ApplyContinuousProtection(st, automatic, false, {}, {}, 1000, 0, 0);
    if (!st.rear_latched || x.left || x.right)
        return false;
    x = ApplyContinuousProtection(st, automatic, true, front, rear, 1000, -500, -500);
    if (x.left || !st.rear_latched)
        return false;
    if (!acknowledge(st, automatic, front, rear, 1000, true) || !automatic.enabled)
        return false;
    x = ApplyContinuousProtection(st, automatic, true, front, rear, 1000, -500, -500);
    if (!x.left || !x.protected_mode)
        return false;
    x = ApplyContinuousProtection(st, automatic, true, front, {true, 130, 1000}, 1000, -500, -500);
    return !x.left && st.rear_latched;
}
static_assert(continuous_checks(), "Continuous protection/ready/latch/unlock lifecycle failed");

#include "guard_link.h"
#include "protection_notice.h"
static_assert(int(ProtectionNotice::FrontStop) == GUARD_NOTICE_FRONT &&
                  int(ProtectionNotice::RearStop) == GUARD_NOTICE_REAR &&
                  int(ProtectionNotice::SensorFault) == GUARD_NOTICE_FAULT &&
                  int(ProtectionNotice::Unlocked) == GUARD_NOTICE_UNLOCKED &&
                  int(ProtectionNotice::UnlockUnsafe) == GUARD_NOTICE_UNSAFE,
              "UART and local safety voice meanings must match");
