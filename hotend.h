/* Hotend (sensor, heater, fan) via the LPC1115 on UART1. No register access: host-testable.
 * Call hotend_rx() for every UART1 byte and hotend_poll() every loop. */
#ifndef HOTEND_H
#define HOTEND_H
#include <stdint.h>
#include "config.h"   /* HOTEND_MAX_TARGET, HOTEND_CUTOFF_C */

void hotend_set_model(int pro);
void hotend_init(uint32_t now, int watchdog_reset);
void hotend_rx(uint8_t byte, uint32_t now);
void hotend_poll(uint32_t now);

int  hotend_set_target(int celsius, uint32_t now);  /* 30..MAX; 0 = off. Returns 0 if refused */
void hotend_off(void);
void hotend_fan(int on);       /* request; forced on while heating, warm or blind (no fresh sensor reading) */
int  hotend_temp(void);        /* approx C, or -1 if no fresh reading */
int  hotend_at_target(void);   /* a target is set and the nozzle is within 2 C of it (or above) */
int  hotend_power(void);       /* commanded heater power, 0..95 % */
int  hotend_raw(void);         /* last raw value, -1 if none (lower = hotter) */
int  hotend_target(void);
int  hotend_fan_is_on(void);
const char *hotend_fault(void);/* 0 = none. Latched until reboot */

void uart1_write(const uint8_t *p, unsigned int n);  /* provided by board.c */
#endif
