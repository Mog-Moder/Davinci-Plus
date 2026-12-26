/* Jr Pro nozzle-board probe: sends ONLY heater-off (Pro format), fans on and status requests,
 * and prints every received byte in hex over USB. Send 'b' to reboot into SAM-BA. */
#include <stdio.h>
#include "sam4e8e.h"
#include "board.h"
#include "usb_cdc.h"
#include "flash.h"

static uint8_t got[200];
static unsigned n;

static void run(uint32_t ms)
{
    for (uint32_t t = millis(); millis() - t < ms; ) {
        uint8_t c;
        wdt_kick(); usb_poll();
        while (uart1_read(&c)) if (n < sizeof got) got[n++] = c;
        if (usb_read(&c) && c == 'b') { usb_detach(); for (uint32_t d = millis(); millis() - d < 300u; ) wdt_kick(); flash_enter_sam_ba(); usb_init(); }
    }
}

int main(void)
{
    static const uint8_t off[9]  = {0x33,0xCC,0x03,0xFC,0x10,0x03,0xE8,0xFB,0x04};
    static const uint8_t req[6]  = {0x11,0xEE,0x00,0xFF,0x00,0xFF};
    static const uint8_t fans[3] = {0x20,0x23,0x21};
    board_init();
    PIOC->PIO_PER = 1u << 15; PIOC->PIO_SODR = 1u << 15; PIOC->PIO_OER = 1u << 15;  /* release nozzle board from reset */
    uart1_write(off, sizeof off);
    lamp_set(1);
    usb_init();
    for (;;) {
        n = 0;
        uart1_write(off, sizeof off); run(100);
        for (int i = 0; i < 3; i++) {
            uint8_t b = fans[i], s = (uint8_t)(b + 1);
            uint8_t f[8] = {0x33,0xCC,0x02,0xFD,b,1,s,(uint8_t)~s};
            uart1_write(f, sizeof f); run(100);
        }
        unsigned cmds = n;
        uart1_write(req, sizeof req); run(600);
        char s[24];
        snprintf(s, sizeof s, "acks %u reply %u:", cmds, n - cmds); usb_print(s);
        for (unsigned i = cmds; i < n; i++) { snprintf(s, sizeof s, " %02X", got[i]); usb_print(s); run(1); }
        usb_print("\r\n");
    }
}
