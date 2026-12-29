#pragma once
#include <array>
#include <cstdint>

// IN1..IN4 indices 0..3. Preserve the physically accepted left-wheel mirror.
constexpr int MotorInput(int wheel, int sign) { return wheel * 2 + ((sign < 0) != (wheel == 0)); }
constexpr unsigned MotorPairPattern(bool forward) {
    const int sign = forward ? 1 : -1;
    return (1U << MotorInput(0, sign)) | (1U << MotorInput(1, sign));
}

using MotorPwmPlan = std::array<uint32_t, 4>;
constexpr int MotorAbs(int value) { return value < 0 ? -value : value; }

// Produce the complete H-bridge vector before touching any output. Keep the
// accepted low-speed friction compensation, but remove the full-duty kick.
constexpr MotorPwmPlan MakeMotorPwmPlan(int throttle, int steer) {
    MotorPwmPlan plan{};
    int mixed[] = {throttle + steer, throttle - steer};
    int scale = 1000;
    for (int value : mixed)
        if (MotorAbs(value) > scale)
            scale = MotorAbs(value);
    for (int wheel = 0; wheel < 2; ++wheel) {
        const int target = mixed[wheel] * 1000 / scale;
        const int magnitude = MotorAbs(target);
        if (magnitude < 120)
            continue;
        const unsigned compensated = 600 + 400 * magnitude / 1000;
        plan[MotorInput(wheel, target > 0 ? 1 : -1)] = (compensated * 1023 + 500) / 1000;
    }
    return plan;
}
constexpr bool MotorPlanSafe(const MotorPwmPlan& plan) {
    return !(plan[0] && plan[1]) && !(plan[2] && plan[3]) && plan[0] <= 1023 && plan[1] <= 1023 &&
           plan[2] <= 1023 && plan[3] <= 1023;
}
constexpr MotorPwmPlan LimitMotorPwmPlan(MotorPwmPlan plan, unsigned cap) {
    if (cap > 1000)
        cap = 1000;
    const unsigned maximum = cap * 1023 / 1000;
    for (auto& duty : plan)
        if (duty > maximum)
            duty = maximum;
    return plan;
}
static_assert(LimitMotorPwmPlan(MakeMotorPwmPlan(1000, 0), 0) == MotorPwmPlan{});
static_assert(LimitMotorPwmPlan(MakeMotorPwmPlan(300, 0), 450) == MotorPwmPlan{0, 460, 460, 0},
              "Cap applies after friction compensation");
static_assert(LimitMotorPwmPlan(MakeMotorPwmPlan(-1000, 0), 650) == MotorPwmPlan{664, 0, 0, 664});
constexpr bool MotorPlanGridSafe() {
    for (int throttle = -1000; throttle <= 1000; throttle += 100)
        for (int steer = -1000; steer <= 1000; steer += 100)
            if (!MotorPlanSafe(MakeMotorPwmPlan(throttle, steer)))
                return false;
    return true;
}
static_assert(4 + MotorInput(0, 1) == 5, "Left forward GPIO5 / IN2");
static_assert(4 + MotorInput(0, -1) == 4, "Left reverse GPIO4 / IN1");
static_assert(4 + MotorInput(1, 1) == 6, "Right forward GPIO6 / IN3");
static_assert(4 + MotorInput(1, -1) == 7, "Right reverse GPIO7 / IN4");
static_assert(MotorPairPattern(true) == 6 && MotorPairPattern(false) == 9);
static_assert(MakeMotorPwmPlan(1000, 0) == MotorPwmPlan{0, 1023, 1023, 0});
static_assert(MakeMotorPwmPlan(-1000, 0) == MotorPwmPlan{1023, 0, 0, 1023});
static_assert(MakeMotorPwmPlan(150, 150) == MotorPwmPlan{0, 737, 0, 0});
static_assert(MakeMotorPwmPlan(150, -150) == MotorPwmPlan{0, 0, 737, 0});
static_assert(MakeMotorPwmPlan(0, 0) == MotorPwmPlan{});
static_assert(MakeMotorPwmPlan(100, 0) == MotorPwmPlan{});
static_assert(MotorPlanGridSafe(), "Never energize both inputs of either bridge");
