#include <string.h>
#include "fwimage.h"

static const char marker[] = FW_MARKER;

static uint32_t word(const uint8_t *p) { return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24; }

int fw_image_check(const struct fat_entry *e, int kind, struct fw_image *out, void (*tick)(void))
{
    if (kind == FW_REVERT ? e->size != FW_FLASH_BYTES : e->size < 1024u || e->size > FW_UPDATE_MAX) return FW_ERR_SIZE;
    struct fat_file f;
    uint8_t b[512];
    uint32_t crc = 0xFFFFFFFFu, done = 0;
    unsigned match = 0;                       /* how much of the marker has been seen (it has no repeated 'D') */
    int found = 0;
    fat_open(&f, e);
    while (done < e->size) {
        if (tick) tick();
        int n = fat_read(&f, b, sizeof b);
        if (n <= 0) return FW_ERR_READ;
        if (!done) {                          /* stack pointer in RAM, reset handler (Thumb) inside the image */
            uint32_t sp = word(b), pc = word(b + 4);
            if (sp <= 0x20000000u || sp > 0x20020000u || !(pc & 1u) || pc < 0x00400000u || pc >= 0x00400000u + e->size)
                return FW_ERR_VECTORS;
        }
        for (int i = 0; i < n; i++) {
            crc ^= b[i];
            for (int k = 0; k < 8; k++) crc = crc >> 1 ^ (0xEDB88320u & (0u - (crc & 1u)));
            if (!found) {
                if (b[i] != (uint8_t)marker[match]) match = 0;
                if (b[i] == (uint8_t)marker[match] && !marker[++match]) found = 1;
            }
        }
        done += (uint32_t)n;
    }
    if (kind == FW_UPDATE && !found) return FW_ERR_MARKER;
    out->size = e->size;
    out->crc = ~crc;
    return 0;
}
