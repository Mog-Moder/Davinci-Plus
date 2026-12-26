/* Menu logic for a 16x4 character LCD. No hardware access: the main loop feeds it state and keys, and carries out
 * the actions it returns. */
#ifndef MENU_H
#define MENU_H
#include <stdint.h>
#include "settings.h"
enum { KEY_UP, KEY_RIGHT, KEY_DOWN, KEY_LEFT, KEY_HOME, KEY_OK };   /* same order as hw/buttons.c */
enum { ACT_NONE, ACT_HOME, ACT_JOG, ACT_PRINT, ACT_DELETE, ACT_RESUME, ACT_CANCEL, ACT_SKIP, ACT_FORMAT, ACT_SAMBA, ACT_ZSTART, ACT_ZDONE, ACT_HEAT, ACT_MOTORDIR, ACT_UPDATE, ACT_REVERT, ACT_LOAD, ACT_UNLOAD, ACT_FIL_DONE };
enum { JOB_NONE, JOB_PRINT, JOB_HOME, JOB_LOAD, JOB_UNLOAD };  /* a running process: its own screen, HOME opens the cancel menu (homing: Resume / Cancel / Skip; others: Resume / Cancel) */
enum { SD_NONE, SD_READY, SD_ERROR };
#define GLYPH_USB '\1'
#define GLYPH_SD  '\2'

struct ui_state {
    int temp;                         /* nozzle C, < 0 = unknown */
    int usb;                          /* serial port open on the PC */
    int sd, sd_err;                   /* SD_*, and the driver's error stage */
    int nfiles;
    const char *(*file)(int i);       /* name of .gcode file i */
    int pos10[4];                     /* X Y Z and the extruder counter in tenths of a mm, for the jog rows */
    int heat_target;                  /* nozzle target C, 0 = heater off (Control > Heat shows it) */
    int heat_wait;                    /* > 0: the print or load / unload is waiting for the nozzle to reach this temperature */
    int job, pct, layer, layers;      /* layers 0 = unknown */
    const char *job_title;            /* top-left text of a print screen, 0 = "Printing" */
    long eta_s;                       /* -1 = unknown */
};

void menu_init(void);
void menu_update(const struct ui_state *s);                /* call before keys and render */
int  menu_key(int key, int *arg);                          /* returns an ACT_*, arg meaning depends on it */
void menu_render(char out[4][17]);
void menu_message(const char *l1, const char *l2);         /* popup, any key closes it */
void menu_zadjust(int on);                                 /* legacy live Z-offset screen: changes all four corners together */
void menu_zcalibrate_start(void);                           /* advanced manual four-corner calibration */
int  menu_zcalibrate_active(void);
void menu_bed_offsets(int out[4]);
int  menu_zcalibrate_seed(void);   /* Z height (hundredths of a mm, never below 0) the Adv Z-offset starts from: the saved bottom-left corner */
int  menu_zadjust_active(void);
void menu_status_screen(char out[4][17], const char *title, const char *a, const char *b, const char *c);   /* own screen, same top row */
void menu_back(void);                                      /* one level up (after a delete) */
void menu_to_root(void);
int  menu_depth(void);                                     /* 0 = main menu */
void menu_pause(void);                                     /* open a print's Resume / Cancel menu */
int  menu_cancel_open(void);                               /* cancel menu showing: the main loop holds new work */
int  menu_timeout_min(void);                               /* 0 = never */
int  menu_usb_mirror(void);                                /* USB mode setting: 1 = "mirror SD": the USB port becomes a drive */
int  menu_zoffset(void);                                   /* hundredths of a mm */
unsigned menu_motor_reverse(void);                         /* bit0 X, bit1 Y, bit2 Z, bit3 extruder */
void menu_settings_get(struct settings *out);
void menu_settings_set(const struct settings *in);         /* loading saved values: does not count as a change */
unsigned menu_settings_rev(void);                          /* goes up whenever a setting changes: save when it does */
#endif
