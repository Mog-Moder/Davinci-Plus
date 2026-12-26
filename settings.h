/* Settings that survive power-off: the record format only. Portable, host-tested.
 * hw/flash.c keeps one compact record in the last 512-byte flash page. */
#ifndef SETTINGS_H
#define SETTINGS_H
#include <stdint.h>

#define SETTING_TMO_COUNT 5          /* 1m, 5m, 15m, 30m, never */
#define SETTING_TMO_DEFAULT 1        /* 5 minutes */
#define SETTING_ZOFF_MAX 500         /* hundredths of a mm */
#define SETTING_LAK_MAX 2000         /* linear advance K, thousandths (config.h LA_K_MAX) */
#define STORE_BYTES 24
#define SETTING_NOZZLE_JR 0
#define SETTING_NOZZLE_JR_PRO 1

struct settings {
    int tmo;        /* index into the menu's light timeout list */
    int usbmode;    /* 0 = execute G-code, 1 = mirror SD */
    int zoff;       /* legacy/common Z offset, hundredths of a mm */
    int rev;        /* reversed motors: bit0 X, bit1 Y, bit2 Z, bit3 extruder */
    int la_k;       /* linear advance K in thousandths (M900); 0 = off. Not held by the menu: fw_main fills it from motion.c */
    int corner[4];  /* bed Z offsets: bottom-left, bottom-right, top-right, top-left, hundredths of a mm */
    int nozzle;     /* 0 = Jr, 1 = Jr Pro */
};

void store_encode(const struct settings *s, uint8_t out[STORE_BYTES]);
int  store_decode(const uint8_t in[STORE_BYTES], struct settings *s);   /* 0 ok, -1 blank / damaged / out of range */
#endif
