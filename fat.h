/* FAT16/FAT32 for the SD card. Root directory only, 512-byte sectors, long names (ASCII), no FAT12.
 * Portable: all card access goes through fat_io, so it is tested on the host against real mkfs.fat images. */
#ifndef FAT_H
#define FAT_H
#include <stdint.h>

struct fat_io {
    int (*read)(uint32_t lba, uint8_t *buf);          /* 0 = ok */
    int (*write)(uint32_t lba, const uint8_t *buf);   /* 0 = ok; may be 0 (read-only) */
};

#define FAT_NAME_MAX 40
#define FAT_MAX_FILES 32

struct fat_entry {
    char name[FAT_NAME_MAX];
    uint32_t size, cluster;
    uint16_t first, last;        /* directory entry numbers: first long-name entry .. short entry */
};

struct fat_file {
    uint32_t left, cluster;
    uint8_t  sec_in_cl, have;
    uint16_t off;
    uint8_t  buf[512];
};

int  fat_mount(const struct fat_io *io);                    /* 0 ok, <0 not a usable FAT16/32 volume */
int  fat_scan(struct fat_entry *out, int max);              /* sorted .gcode files in the root; <0 on error */
void fat_open(struct fat_file *f, const struct fat_entry *e);
int  fat_read(struct fat_file *f, uint8_t *buf, unsigned n);/* bytes read, 0 = end, <0 = error */
int  fat_delete(const struct fat_entry *e);                 /* 0 ok */
int  fat_find(const char *name, struct fat_entry *out);     /* any root file by name (case-insensitive). 0 ok */
int  fat_sectors(const struct fat_entry *e, uint32_t *lba, int max);  /* card sectors of the file, in order; count, or <0 */

/* Quick-format the whole card: MBR with one FAT32 (LBA) partition at sector 2048, volume label DAVINCI.
 * total_sectors = card size in 512-byte sectors. tick(percent) is called as it goes (may be 0); a nonzero return aborts.
 * 0 ok, -1 card too small / read-only, -2 no valid FAT32 layout, -3 write failed, -4 aborted. Needs card >= ~36 MB. */
int  fat_format(const struct fat_io *card, uint32_t total_sectors, int (*tick)(int percent));
#endif
