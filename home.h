#ifndef HOME_H
#define HOME_H
#include <stdint.h>
void home_start(unsigned axes);        /* bit0 X, bit1 Y, bit2 Z */
int  home_tick(uint32_t now_ms);       /* 0 running, 1 done, -1 failed */
unsigned home_done(void);              /* axes with a known position */
void home_forget(unsigned axes);
int  home_skip(void);                  /* skip the axis being homed; 1 = nothing left */
const char *home_error(void);
#endif
