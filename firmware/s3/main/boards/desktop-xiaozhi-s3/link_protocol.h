#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#define LINK_FRAME_SIZE 18
enum {
    LINK_HELLO = 1,
    LINK_DRIVE = 2,
    LINK_STOP = 3,
    LINK_ARM = 4,
    LINK_GUARD_ACK = 5,
    LINK_VOICE_DIAG = 6,
    LINK_STATUS = 128,
    LINK_GUARD_STATUS = 129,
    LINK_GUARD_RANGES = 130,
    LINK_GUARD_BASES = 131
};
typedef struct {
    uint8_t type;
    uint16_t seq;
    uint32_t session;
    uint8_t data[4];
} link_frame_t;
typedef struct {
    uint8_t bytes[LINK_FRAME_SIZE];
    size_t used;
} link_parser_t;
typedef void (*link_receiver_t)(const link_frame_t*, void*);
void link_encode(const link_frame_t*, uint8_t out[LINK_FRAME_SIZE]);
void link_feed(link_parser_t*, const uint8_t*, size_t, link_receiver_t, void*);
bool link_protocol_selftest(void);
bool link_seq_newer(uint16_t next, uint16_t previous);
