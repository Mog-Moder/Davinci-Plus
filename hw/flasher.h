/* Rewrites the whole chip from a file on the SD card. Runs entirely from RAM. */
#ifndef FLASHER_H
#define FLASHER_H
#include <stdint.h>

struct flasher_job {
    const uint32_t *lba;          /* card sectors of the file, in order (must be in RAM) */
    uint32_t nsec, size, crc;     /* sectors, file bytes, CRC-32 of those bytes */
    int sdhc;                     /* card is block addressed */
    int keep_settings;            /* put our settings page back after the erase */
};

/* Returns only if the flash was NOT touched: -1 the RAM SD read failed, -2 it read different data,
 * -3 the boot bit would not clear. Otherwise resets: into the new image, or into SAM-BA if it never verified. */
#ifdef __arm__
__attribute__((long_call))
#endif
int flasher_run(const struct flasher_job *job);
#endif
