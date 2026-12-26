#ifndef SDCSD_H
#define SDCSD_H
#include <stdint.h>
/* Card size in 512-byte sectors from the 16-byte CSD register (byte 0 = bits 127..120). 0 = not understood. */
uint32_t csd_sectors(const uint8_t csd[16]);
#endif
