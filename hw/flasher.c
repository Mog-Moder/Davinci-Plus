/* Order of work, so that a failure at any point can be recovered:
 *   1. read the whole file with the RAM code below and compare its CRC (nothing changed yet)
 *   2. clear GPNVM bit 1: from here a reset or power cut starts the ROM loader (SAM-BA), not a half-written image
 *   3. unlock, erase all, write, verify (up to 3 rounds)
 *   4. only after a good verify: set GPNVM bit 1 again (boot from flash) and reset
 * EVERYTHING here must be in RAM: no calls into flash, no library functions (memcpy), no tables. The Makefile
 * checks that this file has no external references. Interrupts stay off (the vector table is in flash).
 * The register access is in flasher_hw.h. */
#pragma GCC optimize ("no-tree-loop-distribute-patterns", "no-jump-tables")
#include "flasher.h"
#include "flasher_hw.h"

#define PAGE      512u
#define PAGES     1024u
#define LOCK_STEP 16u                 /* pages per lock region */
#define SET_PAGE  (PAGES - 1u)

#define CMD_WP   0x01u
#define CMD_EA   0x05u
#define CMD_CLB  0x09u
#define CMD_SGPB 0x0Bu
#define CMD_CGPB 0x0Cu
#define CMD_GGPB 0x0Du

static uint32_t sector[PAGE / 4], saved[PAGE / 4];

RAMFUNC static uint32_t crc_add(uint32_t crc, const uint8_t *p, uint32_t n)
{
    while (n--) {
        crc ^= *p++;
        for (int k = 0; k < 8; k++) crc = crc >> 1 ^ (0xEDB88320u & (0u - (crc & 1u)));
    }
    return crc;
}

RAMFUNC static int read_sector(const struct flasher_job *j, uint32_t i)
{
    for (int attempt = 0; attempt < 8; attempt++)
        if (!hw_sd_read(j->sdhc ? j->lba[i] : j->lba[i] * PAGE, sector)) return 0;
    return -1;
}

/* one page from `src` (RAM) into the erased flash */
RAMFUNC static int write_page(uint32_t page, const uint32_t *src)
{
    volatile uint32_t *dst = hw_latch(page);
    for (uint32_t i = 0; i < PAGE / 4; i++) dst[i] = src[i];
    hw_barrier();
    return hw_efc(CMD_WP, page) ? -1 : 0;
}

RAMFUNC static int program(const struct flasher_job *j)
{
    for (uint32_t p = 0; p < PAGES; p += LOCK_STEP) hw_efc(CMD_CLB, p);
    if (hw_efc(CMD_EA, 0)) return -1;
    for (uint32_t i = 0; i < j->nsec; i++) {
        if (read_sector(j, i)) return -1;
        uint32_t used = j->size - i * PAGE;
        if (used < PAGE) for (uint32_t k = used; k < PAGE; k++) ((uint8_t *)sector)[k] = 0xFF;
        if (write_page(i, sector)) return -1;
        hw_blink(i);
    }
    if (j->keep_settings && j->nsec <= SET_PAGE && write_page(SET_PAGE, saved)) return -1;
    return ~crc_add(0xFFFFFFFFu, hw_flash(), j->size) == j->crc ? 0 : -1;
}

RAMFUNC int flasher_run(const struct flasher_job *job)
{
    struct flasher_job j;                                     /* field by field: a struct copy may call memcpy */
    j.lba = job->lba; j.nsec = job->nsec; j.size = job->size; j.crc = job->crc;
    j.sdhc = job->sdhc; j.keep_settings = job->keep_settings;

    hw_begin();                                               /* interrupts off */
    uint32_t crc = 0xFFFFFFFFu;
    for (uint32_t i = 0; i < j.nsec; i++) {
        if (read_sector(&j, i)) { hw_end(); return -1; }
        uint32_t left = j.size - i * PAGE;
        crc = crc_add(crc, (const uint8_t *)sector, left < PAGE ? left : PAGE);
    }
    if (~crc != j.crc) { hw_end(); return -2; }

    for (uint32_t i = 0; i < PAGE / 4; i++) saved[i] = ((const volatile uint32_t *)(hw_flash() + SET_PAGE * PAGE))[i];

    hw_efc(CMD_CGPB, 1);
    hw_efc(CMD_GGPB, 0);
    if (hw_efc_result() & 2u) { hw_end(); return -3; }

    for (int round = 0; round < 3; round++) {
        if (!program(&j)) { hw_efc(CMD_SGPB, 1); break; }
    }
    hw_reset();                                               /* good: the new image. Never verified: SAM-BA */
    return 0;
}
