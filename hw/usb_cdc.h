/* Minimal polled USB CDC serial port for the SAM4E UDP peripheral. */
#ifndef USB_CDC_H
#define USB_CDC_H
#include <stdint.h>
void usb_init(void);
void usb_mode_begin(int msc);        /* 0 = serial port, 1 = USB drive (see msc.h): unplug from the PC ... */
void usb_mode_end(void);             /* ... and plug in again, at least 300 ms later */
void usb_detach(void);               /* drop the D+ pull-up: the PC sees the device unplugged */
void usb_poll(void);                 /* call as often as possible */
int  usb_port_open(void);            /* host has opened the COM port (DTR) */
void usb_print(const char *s);       /* queued; dropped if closed or full */
int  usb_read(uint8_t *c);           /* 1 if a received byte was returned */
#endif
