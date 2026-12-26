/* SAM4E flash controller (EEFC). A command runs from RAM with interrupts off: the CPU must not fetch from flash
 * while the controller is busy. The settings page is the last page of the chip (page 1023). */
#include <string.h>
#include "sam4e8e.h"
#include "board.h"
#include "flash.h"

#define FLASH_BASE 0x00400000u
#define PAGE_BYTES 512u

/* Runs from RAM. fcr == 0 only waits (and reads FSR, which clears stale error flags). Returns every FSR value seen
 * ORed together: the error flags clear on read, so a single read after the loop would lose them. */
__attribute__((section(".ramfunc"), noinline, long_call))
static uint32_t efc_run(uint32_t fcr)
{
    uint32_t st = 0, s;
    if (fcr) EFC->EEFC_FCR = fcr;
    do { s = EFC->EEFC_FSR; st |= s; } while (!(s & EEFC_FSR_FRDY));
    return st;
}

static uint32_t cmd(uint32_t command, uint32_t arg)
{
    return efc_run(EEFC_FCR_FKEY_PASSWD | EEFC_FCR_FARG(arg) | command);
}

static uint32_t last_diag;

void flash_settings_read(uint8_t *out, unsigned n)
{
    if (n > PAGE_BYTES) n = PAGE_BYTES;
    memcpy(out, (const void *)FLASH_SETTINGS_ADDR, n);
}

static void fill_latch(const uint32_t *image)
{
    volatile uint32_t *dst = (volatile uint32_t *)FLASH_SETTINGS_ADDR;
    for (unsigned i = 0; i < PAGE_BYTES / 4; i++) dst[i] = image[i];   /* 32-bit words, ascending: fills the page latch */
    __DSB();                                                           /* the latch writes must land before the command */
}

/* One attempt. mode 0: EWP (erase + write in one command). mode 1: erase the whole 64 KB sector (ES), then WP.
 * Returns FSR error bits (0 = none), +0x10 if the readback differs. */
static uint32_t attempt(const uint32_t *image, uint32_t page, int mode)
{
    uint32_t bad = EEFC_FSR_FCMDE | EEFC_FSR_FLOCKE | EEFC_FSR_FLERR, st = 0;
    __disable_irq();
    efc_run(0);                                                      /* flash idle, stale flags cleared */
    st |= cmd(EEFC_FCR_FCMD_CLB, page);                              /* the region may be locked by whoever flashed us */
    if (mode == 0) {
        fill_latch(image);
        st |= cmd(EEFC_FCR_FCMD_EWP, page);
    } else {
        st |= cmd(EEFC_FCR_FCMD_ES, page);
        fill_latch(image);
        st |= cmd(EEFC_FCR_FCMD_WP, page);
    }
    __enable_irq();
    wdt_kick();
    uint32_t r = st & bad;
    if (!r && memcmp((const void *)FLASH_SETTINGS_ADDR, image, PAGE_BYTES)) r |= 0x10;
    return r;
}

/* Tries EWP first, then ES + WP. The settings sector (0x470000-0x47FFFF) holds no code (the linker asserts it). */
int flash_settings_write(const uint8_t *data, unsigned n)
{
    uint32_t page = (FLASH_SETTINGS_ADDR - FLASH_BASE) / PAGE_BYTES;
    uint32_t image[PAGE_BYTES / 4];
    if (n > PAGE_BYTES) return -1;
    memset(image, 0xFF, sizeof image);
    memcpy(image, data, n);

    wdt_kick();
    uint32_t a = attempt(image, page, 0);
    if (!a) { last_diag = 0; return 0; }
    uint32_t b = attempt(image, page, 1);
    last_diag = (a & 0xFF) | (b & 0xFF) << 8;
    return b ? ((a & 0x10 || b & 0x10) ? -3 : -2) : 0;
}

uint32_t flash_settings_diag(void) { return last_diag; }

int flash_enter_sam_ba(void)
{
    wdt_kick();
    __disable_irq();
    cmd(EEFC_FCR_FCMD_CGPB, 1);                                  /* GPNVM bit 1 = 0: boot the ROM loader at the next reset */
    cmd(EEFC_FCR_FCMD_GGPB, 0);
    uint32_t bits = EFC->EEFC_FRR;
    if (bits & 2u) { __enable_irq(); return -1; }               /* still set: stay in our firmware */
    RSTC->RSTC_CR = RSTC_CR_KEY(0xA5) | RSTC_CR_PROCRST | RSTC_CR_PERRST;
    for (;;) { }
}
