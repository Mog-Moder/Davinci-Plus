/* USB mass storage (bulk-only, SCSI transparent) over the SD card: "mirror SD" mode.
 * Hardware-free: it talks to the USB bulk endpoints and the SD card through the functions below. */
#ifndef MSC_H
#define MSC_H
#include <stdint.h>

/* provided by hw/usb_cdc.c and hw/sd.c */
int  usb_bulk_out(uint8_t *buf, unsigned max);       /* bytes of a received packet, -1 if none */
int  usb_bulk_in(const uint8_t *buf, unsigned n);    /* 1 = packet queued, 0 = busy or halted, try again */
int  usb_bulk_in_ready(void);                        /* 1 = usb_bulk_in would accept a packet right now */
void usb_stall(int in);                              /* halt the bulk IN (1) or OUT (0) endpoint */
int  usb_stalled(int in);
int  usb_msc_reset_requested(void);                  /* host sent Bulk-Only Reset; reading clears it */
int  sd_read(uint32_t lba, uint8_t *buf);
int  sd_write(uint32_t lba, const uint8_t *buf);
uint32_t sd_sectors(void);
/* streaming: one SD command for a whole READ(10) / WRITE(10); data in order, n bytes (multiple of 4) at a time. 0 = ok */
int  sd_rd_begin(uint32_t lba, uint32_t blocks);
int  sd_rd_data(uint8_t *buf, unsigned n);
int  sd_rd_end(void);
int  sd_wr_begin(uint32_t lba, uint32_t blocks);
int  sd_wr_data(const uint8_t *buf, unsigned n);
int  sd_wr_end(void);
void sd_stream_abort(void);

void msc_reset(void);        /* back to waiting for a command */
void msc_media(int present); /* card in and initialised */
void msc_poll(void);         /* call often: moves at most one packet */
int  msc_busy(void);         /* a command is in progress (keep calling msc_poll) */
int  msc_ejected(void);      /* the PC ejected the drive ("Eject" / "Safely remove"); stays 1 until the card is pulled or msc_reset() */
#endif
