/* Checks a firmware file on the SD card before anything is erased. Portable. */
#ifndef FWIMAGE_H
#define FWIMAGE_H
#include <stdint.h>
#include "fat.h"

#define FW_FLASH_BYTES  524288u
#define FW_UPDATE_MAX   (508u * 1024u)        /* the linker's limit: the settings page stays above it */
#define FW_MAX_SECTORS  1024
#define FW_MAX_NOZZLE_C 50
/* Every image with an updater contains this text (it is this constant). An update file without it is refused. */
#define FW_MARKER       "DVFW:dv1J00A000:davinci+"

enum { FW_UPDATE, FW_REVERT };
enum { FW_ERR_SIZE = -1, FW_ERR_VECTORS = -2, FW_ERR_MARKER = -3, FW_ERR_READ = -4 };

struct fw_image { uint32_t size, crc; };

/* FW_UPDATE: our own image. FW_REVERT: a full 512 KB dump. tick (may be 0) is called once per sector. 0 ok. */
int fw_image_check(const struct fat_entry *e, int kind, struct fw_image *out, void (*tick)(void));
#endif
