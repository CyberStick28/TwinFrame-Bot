#pragma once
#include <cstdint>
enum class ProtectionNotice : uint8_t {
    None,
    FrontStop,
    RearStop,
    SensorFault,
    Unlocked,
    UnlockUnsafe
};
