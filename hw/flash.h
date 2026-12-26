/* On-chip flash: the settings page, and the switch into the ROM SAM-BA loader. */
#ifndef FLASH_H
#define FLASH_H
#include <stdint.h>
#define FLASH_SETTINGS_ADDR 0x0047FE00u   /* last 512-byte page; the linker keeps the firmware image below it */

void flash_settings_read(uint8_t *out, unsigned n);          /* n <= 512 */
int  flash_settings_write(const uint8_t *data, unsigned n);  /* erase + program the page. 0 ok. Interrupts are off for ~10 ms */
uint32_t flash_settings_diag(void);                          /* after a failed write: bits 0-7 EWP try, 8-15 ES+WP try; 2 cmd err, 4 lock err, 8 flash err, 0x10 readback differs */
int  flash_enter_sam_ba(void);                               /* does not return on success; returns <0 if the boot bit did not clear */
#endif
