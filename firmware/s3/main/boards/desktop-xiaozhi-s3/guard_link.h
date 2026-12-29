#pragma once
#include <stdint.h>
enum {
    GUARD_LINK_VERSION = 1,
    GUARD_ENABLED = 1,
    GUARD_FRONT_VALID = 2,
    GUARD_REAR_VALID = 4,
    GUARD_FRONT_CALIBRATED = 8,
    GUARD_REAR_CALIBRATED = 16,
    GUARD_FRONT_LOCKED = 32,
    GUARD_REAR_LOCKED = 64,
    GUARD_BUSY = 128,
    GUARD_READY_MASK = 31,
    GUARD_NOTICE_NONE = 0,
    GUARD_NOTICE_FRONT = 1,
    GUARD_NOTICE_REAR = 2,
    GUARD_NOTICE_FAULT = 3,
    GUARD_NOTICE_UNLOCKED = 4,
    GUARD_NOTICE_UNSAFE = 5
};
typedef struct {
    uint8_t flags, notice, event_id;
    uint16_t front_mm, rear_mm, front_base_mm, rear_base_mm;
} guard_link_snapshot_t;
