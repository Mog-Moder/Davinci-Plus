#ifndef BOARD_H
#define BOARD_H
#include <stddef.h>
#include <stdint.h>
void     board_init(void);
uint32_t millis(void);
void     wdt_kick(void);
void     lamp_set(int on);               /* inside LED + LCD backlight */
void     uart1_write(const uint8_t *p, unsigned int n);
int      uart1_read(uint8_t *byte);      /* 1 if a byte was available */
#endif
