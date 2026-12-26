#ifndef SD_H
#define SD_H
#include <stdint.h>
int  sd_card_present(void);               /* card-detect switch (PA25 high = card in) */
int  sd_init(void);                       /* 0 ok. Needs a card; sets sd_error() otherwise */
int  sd_read(uint32_t lba, uint8_t *buf);   /* one 512-byte block, 0 ok */
int  sd_write(uint32_t lba, const uint8_t *buf);
uint32_t sd_sectors(void);               /* card size in 512-byte sectors (from the CSD), 0 = unknown or no card */
int  sd_ready(void);                      /* card initialised */
int  sd_is_hc(void);                      /* 1 = block addressed (SDHC), 0 = byte addressed */
int  sd_error(void);                      /* stage that failed last: see sd.c */
/* streaming (one command for many blocks), used by the USB drive. begin ... data (n bytes, multiple of 4, in order) ... end.
 * Always finish with sd_*_end(); an interrupted transfer is cleaned up by sd_stream_abort(). 0 = ok. */
int  sd_rd_begin(uint32_t lba, uint32_t blocks);
int  sd_rd_data(uint8_t *buf, unsigned n);
int  sd_rd_end(void);
int  sd_wr_begin(uint32_t lba, uint32_t blocks);
int  sd_wr_data(const uint8_t *buf, unsigned n);
int  sd_wr_end(void);
void sd_stream_abort(void);
#endif
