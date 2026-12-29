#include "link_protocol.h"
#include <string.h>
static uint16_t crc16(const uint8_t* p, size_t n) {
    uint16_t crc = 0xffff;
    while (n--) {
        crc ^= (uint16_t)*p++ << 8;
        for (int i = 0; i < 8; ++i)
            crc = (crc & 0x8000) ? (crc << 1) ^ 0x1021 : crc << 1;
    }
    return crc;
}
bool link_seq_newer(uint16_t next, uint16_t previous) {
    uint16_t delta = next - previous;
    return delta != 0 && delta < 0x8000;
}
void link_encode(const link_frame_t* f, uint8_t b[LINK_FRAME_SIZE]) {
    b[0] = 0xa5;
    b[1] = 0x5a;
    b[2] = 1;
    b[3] = f->type;
    b[4] = 4;
    b[5] = 0;
    b[6] = f->seq;
    b[7] = f->seq >> 8;
    for (int i = 0; i < 4; ++i)
        b[8 + i] = f->session >> (8 * i);
    memcpy(b + 12, f->data, 4);
    uint16_t crc = crc16(b, 16);
    b[16] = crc;
    b[17] = crc >> 8;
}
void link_feed(link_parser_t* p, const uint8_t* bytes, size_t n, link_receiver_t receive,
               void* ctx) {
    while (n--) {
        p->bytes[p->used++] = *bytes++;
        for (;;) {
            if (!p->used)
                break;
            if (p->bytes[0] != 0xa5 || (p->used >= 2 && p->bytes[1] != 0x5a)) {
                memmove(p->bytes, p->bytes + 1, --p->used);
                continue;
            }
            if (p->used < LINK_FRAME_SIZE)
                break;
            uint8_t* b = p->bytes;
            if (b[2] == 1 && b[4] == 4 && b[5] == 0 &&
                crc16(b, 16) == (uint16_t)(b[16] | b[17] << 8)) {
                link_frame_t f = {.type = b[3], .seq = b[6] | b[7] << 8};
                for (int i = 0; i < 4; ++i)
                    f.session |= (uint32_t)b[8 + i] << (8 * i);
                memcpy(f.data, b + 12, 4);
                p->used = 0;
                receive(&f, ctx);
                break;
            }
            memmove(p->bytes, p->bytes + 1, --p->used);
        }
    }
}
typedef struct {
    int count;
    link_frame_t last;
} probe_t;
static void probe(const link_frame_t* f, void* ctx) {
    probe_t* p = ctx;
    p->count++;
    p->last = *f;
}
bool link_protocol_selftest(void) {
    // CRC-CCITT-FALSE standard known-answer vector, fragmentation, corruption and
    // resynchronization.
    if (crc16((const uint8_t*)"123456789", 9) != 0x29b1)
        return false;
    link_frame_t f = {.type = LINK_HELLO, .seq = 65535, .session = 0x12345678};
    uint8_t b[18];
    link_encode(&f, b);
    link_parser_t parser = {0};
    probe_t p = {0};
    link_feed(&parser, b, 7, probe, &p);
    if (p.count)
        return false;
    link_feed(&parser, b + 7, 11, probe, &p);
    if (p.count != 1 || p.last.session != f.session || p.last.seq != 65535)
        return false;
    b[12] ^= 1;
    link_feed(&parser, b, 18, probe, &p);
    if (p.count != 1)
        return false;
    const uint8_t noise[] = {0, 0xa5, 0xa5, 0x13, 0x5a};
    link_feed(&parser, noise, sizeof(noise), probe, &p);
    b[12] ^= 1;
    link_feed(&parser, b, 18, probe, &p);
    link_feed(&parser, b, 18, probe, &p);
    if (p.count != 3)
        return false;
    const uint8_t types[] = {LINK_GUARD_ACK, LINK_GUARD_STATUS, LINK_GUARD_RANGES,
                             LINK_GUARD_BASES};
    for (unsigned i = 0; i < sizeof(types); ++i) {
        f.type = types[i];
        f.data[0] = 0x12;
        f.data[1] = 0x34;
        f.data[2] = 0x56;
        f.data[3] = 0x78;
        link_encode(&f, b);
        link_feed(&parser, b, 1, probe, &p);
        link_feed(&parser, b + 1, 17, probe, &p);
        if (p.count != 4 + (int)i || p.last.type != types[i] || memcmp(p.last.data, f.data, 4))
            return false;
    }
    return link_seq_newer(0, 65535) && !link_seq_newer(7, 7) && !link_seq_newer(6, 7);
}
