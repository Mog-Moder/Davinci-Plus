#include "settings.h"

static uint32_t sum(const uint8_t *p, unsigned n)        /* FNV-1a */
{
    uint32_t h = 2166136261u;
    while (n--) { h ^= *p++; h *= 16777619u; }
    return h;
}

void store_encode(const struct settings *s, uint8_t out[STORE_BYTES])
{
    for (int i = 0; i < STORE_BYTES; i++) out[i] = 0;
    int lak = s->la_k < 0 ? 0 : s->la_k > SETTING_LAK_MAX ? SETTING_LAK_MAX : s->la_k;
    out[0] = 'D'; out[1] = 'V'; out[2] = '+'; out[3] = 1;               /* v1 record; corner offsets sit in bytes 12..19, checksum moves to 20..23 */
    out[4] = (uint8_t)s->tmo; out[5] = (uint8_t)s->usbmode;
    out[8] = (uint8_t)(int16_t)s->zoff; out[9] = (uint8_t)((uint16_t)(int16_t)s->zoff >> 8);
    out[6] = (uint8_t)s->rev;
    out[7] = (uint8_t)s->nozzle;
    out[10] = (uint8_t)lak; out[11] = (uint8_t)((unsigned)lak >> 8);
    for (int k = 0; k < 4; k++) {
        int v = s->corner[k] < -SETTING_ZOFF_MAX ? -SETTING_ZOFF_MAX : s->corner[k] > SETTING_ZOFF_MAX ? SETTING_ZOFF_MAX : s->corner[k];
        out[12 + k * 2] = (uint8_t)(int16_t)v;
        out[13 + k * 2] = (uint8_t)((uint16_t)(int16_t)v >> 8);
    }
    uint32_t h = sum(out, 20);
    out[20] = (uint8_t)h; out[21] = (uint8_t)(h >> 8); out[22] = (uint8_t)(h >> 16); out[23] = (uint8_t)(h >> 24);
}

int store_decode(const uint8_t in[STORE_BYTES], struct settings *s)
{
    if (in[0] != 'D' || in[1] != 'V' || in[2] != '+' || in[3] != 1) return -1;
    /* Current layout: 20 payload bytes, checksum at 20. Older records stop at byte 11 with the checksum at 12 and carry no corners. */
    int with_corners = 1;
    uint32_t h = sum(in, 20);
    if (in[20] != (uint8_t)h || in[21] != (uint8_t)(h >> 8) || in[22] != (uint8_t)(h >> 16) || in[23] != (uint8_t)(h >> 24)) {
        with_corners = 0;
        h = sum(in, 12);
        if (in[12] != (uint8_t)h || in[13] != (uint8_t)(h >> 8) || in[14] != (uint8_t)(h >> 16) || in[15] != (uint8_t)(h >> 24)) return -1;
    }
    int zoff = (int16_t)(in[8] | (in[9] << 8));
    int lak = in[10] | (in[11] << 8);
    if (in[4] >= SETTING_TMO_COUNT || in[5] > 1 || in[6] > 15 || in[7] > SETTING_NOZZLE_JR_PRO || zoff > SETTING_ZOFF_MAX || zoff < -SETTING_ZOFF_MAX || lak > SETTING_LAK_MAX) return -1;
    int c[4];
    for (int k = 0; k < 4; k++) {
        c[k] = with_corners ? (int16_t)(in[12 + k * 2] | (in[13 + k * 2] << 8)) : zoff;
        if (c[k] > SETTING_ZOFF_MAX || c[k] < -SETTING_ZOFF_MAX) return -1;
    }
    s->tmo = in[4]; s->usbmode = in[5]; s->zoff = zoff; s->rev = in[6]; s->nozzle = in[7]; s->la_k = lak;
    for (int k = 0; k < 4; k++) s->corner[k] = c[k];
    return 0;
}
