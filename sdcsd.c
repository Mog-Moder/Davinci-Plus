#include "sdcsd.h"

uint32_t csd_sectors(const uint8_t c[16])
{
    unsigned ver = c[0] >> 6;
    if (ver == 1) {                                   /* SDHC / SDXC: C_SIZE bits 69..48 */
        uint32_t size = ((uint32_t)(c[7] & 0x3F) << 16) | ((uint32_t)c[8] << 8) | c[9];
        return (size + 1u) * 1024u;
    }
    if (ver == 0) {                                   /* standard capacity */
        unsigned blk = c[5] & 0x0F;                   /* READ_BL_LEN */
        uint32_t size = ((uint32_t)(c[6] & 3) << 10) | ((uint32_t)c[7] << 2) | (c[8] >> 6);
        unsigned mult = ((c[9] & 3) << 1) | (c[10] >> 7);
        if (blk < 9 || blk > 12) return 0;
        uint64_t bytes = ((uint64_t)(size + 1u) << (mult + 2)) << blk;
        return (uint32_t)(bytes / 512u);
    }
    return 0;
}
