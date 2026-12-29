#pragma once

enum class ChassisTransport { Waiting, Uart, Direct };

// Assumes the detection wire is intact and C3 is removed/inserted with power off.
// A missing detection signal alone never overrides a responsive C3.
class TransportSelector {
public:
    constexpr ChassisTransport Select(bool detected, bool uart_fresh, long long now_us) {
        if (uart_fresh) {
            absent_since_ = -1;
            return ChassisTransport::Uart;
        }
        if (detected) {
            absent_since_ = -1;
            return ChassisTransport::Waiting;
        }
        if (absent_since_ < 0)
            absent_since_ = now_us;
        return now_us - absent_since_ >= 2000000 ? ChassisTransport::Direct
                                                 : ChassisTransport::Waiting;
    }

private:
    long long absent_since_ = -1;
};

// Execute requirements against the actual selector at compile time on the real target compiler.
// No GPIO writes, test firmware, host compiler, or runtime task is needed.
constexpr bool TransportSelectorSelfTest() {
    using T = ChassisTransport;
    struct Case {
        bool reset, detected, uart;
        long long time;
        T expected;
    };
    constexpr Case cases[] = {
        {true, false, false, 0, T::Waiting},         // no output at boot
        {false, false, false, 1999999, T::Waiting},  // full absence debounce
        {false, false, false, 2000000, T::Direct},
        {false, true, false, 2000010, T::Waiting},   // HIGH revokes direct
        {false, false, false, 2100000, T::Waiting},  // bounce restarts timer
        {false, false, true, 2200000, T::Uart},      // valid reply wins over LOW
        {false, false, false, 2300000, T::Waiting},  // UART loss is not immediate direct
        {false, false, false, 4299999, T::Waiting},
        {false, false, false, 4300000, T::Direct},
        {false, false, true, 4400000, T::Uart},  // recovered C3 revokes direct
        {true, true, false, 0, T::Waiting},
        {false, true, false, 9000000, T::Waiting},  // silent but detected C3 stays high-Z
        {false, true, true, 9000010, T::Uart},
    };
    TransportSelector selector;
    for (const auto& item : cases) {
        if (item.reset)
            selector = TransportSelector();
        if (selector.Select(item.detected, item.uart, item.time) != item.expected)
            return false;
    }
    return true;
}
static_assert(TransportSelectorSelfTest(), "C3 ownership selection requirements failed");
