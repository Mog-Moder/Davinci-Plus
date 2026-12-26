/* Davinci+ firmware: menu, USB G-code and SD printing in one image.
 *
 * Who may move the machine: the main loop runs one thing at a time.
 *   - USB lines run when nothing else is moving (a print only answers M105/M112/M114/M119).
 *   - Menu actions (home, jog) run when nothing is moving.
 *   - A print feeds its own lines one at a time, and holds them while the cancel menu is open.
 * Heating: M104/M109 (USB or SD file) and Control > Heat set the nozzle target. M109 makes the line wait (state `heating`)
 * until hotend_at_target(). hotend.c switches the target off after 3 min unless it is set again, so this loop re-sets it
 * every 500 ms while a source (menu, USB, print) owns it; any print end, M112, a USB port close (USB heat) or 10 min without
 * a key press (menu heat) turns it off. A heater that goes off by itself (fault) stops the print / reports it.
 * HOME = back in the menus; during a print it opens Resume / Cancel, during homing Resume / Cancel / Skip; on a USB-started
 * move it is an emergency stop (M999 over USB clears it) and on a USB M109 wait it cancels the heating. */
#include <stdio.h>
#include <string.h>
#include "sam4e8e.h"
#include "board.h"
#include "buttons.h"
#include "lcd.h"
#include "sd.h"
#include "flash.h"
#include "flasher.h"
#include "fwimage.h"
#include "settings.h"
#include "usb_cdc.h"
#include "msc.h"
#include "stepper.h"
#include "motion.h"
#include "hotend.h"
#include "gcode.h"
#include "home.h"
#include "fat.h"
#include "job.h"
#include "menu.h"

#define MOTOR_IDLE_MS 120000u

enum { HEAT_NONE, HEAT_MENU, HEAT_USB, HEAT_PRINT };   /* who asked for the current nozzle target */

enum { OWN_NONE, OWN_USB, OWN_MENU };

static struct fat_entry files[FAT_MAX_FILES];
static int nfiles, sd_state, sd_err;
static const struct fat_io fio = { sd_read, sd_write };

static int moving, homing, home_paused, owner, printing;
static int msc_on;                             /* the USB port is a drive showing the SD card (mirror mode) */
static int mirror_off;                         /* the PC ejected the drive: no mirror until the card is changed or the setting is toggled */
static uint32_t replug_at;                     /* while changing mode the cable is "unplugged" until this time (0 = not changing) */
static int heating, heat_src;                  /* heating: an M109 line is waiting for the nozzle */
static unsigned homing_req;
static uint32_t idle_since, active;
static char done_reply[96];
static uint32_t dwell_end;                     /* G4: a "move" that lasts until this time */
static int dwelling;
static char held[96];                          /* print line waiting for the queued moves to finish */
static int have_held, file_end;
static int fil, fil_heating, fil_prev_target, fil_prev_src;   /* Control > Load / Unload: fil = JOB_LOAD, JOB_UNLOAD or 0 */
static float fil_done_mm, fil_push_mm;
static void fil_end(const char *l1, const char *l2);

static void say(const char *s) { usb_print(s); usb_print("\r\n"); }
static const char *file_name(int i) { return i >= 0 && i < nfiles ? files[i].name : ""; }

static void pump(uint32_t now)
{
    uint8_t c;
    while (uart1_read(&c)) hotend_rx(c, now);
    hotend_poll(now);
}

static int zlive, zpending, zpositioning;       /* Z-offset mode / homing / initial Z positioning */

static void ui_build(struct ui_state *st, uint32_t now)
{
    float pos[3];
    gcode_position(pos);
    memset(st, 0, sizeof *st);
    st->temp = hotend_temp(); st->usb = usb_port_open(); st->sd = sd_state; st->sd_err = sd_err;
    st->nfiles = nfiles; st->file = file_name;
    for (int k = 0; k < 3; k++) st->pos10[k] = (int)(pos[k] * 10.0f + (pos[k] < 0 ? -0.5f : 0.5f));
    float e = gcode_e_position();
    st->pos10[3] = (int)(e * 10.0f + (e < 0 ? -0.5f : 0.5f));
    st->heat_target = hotend_target();
    st->heat_wait = heating || fil_heating ? hotend_target() : 0;
    st->job = printing ? JOB_PRINT : homing ? JOB_HOME : fil;
    st->job_title = printing && gcode_message()[0] ? gcode_message() : 0;
    st->pct = job_percent(); st->layer = job_layer(); st->layers = job_layers(); st->eta_s = printing ? job_eta_s(now) : -1;
    if (printing && gcode_progress() >= 0) st->pct = gcode_progress();                  /* M73 from the slicer wins */
    if (printing && gcode_time_left() >= 0) st->eta_s = gcode_time_left();
}

/* own full-screen messages (format, SAM-BA) still get the normal top row: name, temperature, USB, SD */
static void status_screen(const char *title, const char *a, const char *b, const char *c)
{
    struct ui_state st;
    char s[4][17];
    ui_build(&st, millis());
    menu_update(&st);
    menu_status_screen(s, title, a, b, c);
    lcd_show(s);
}

/* ---- SD ---- */
static void sd_mount(void)
{
    nfiles = 0; sd_state = SD_ERROR; sd_err = 0;
    if (sd_init()) { sd_err = sd_error(); return; }
    int rc = fat_mount(&fio);
    if (rc) { sd_err = 100 - rc; return; }          /* 101.. = not a FAT16/32 volume */
    int n = fat_scan(files, FAT_MAX_FILES);
    if (n < 0) { sd_err = 120; return; }
    nfiles = n; sd_state = SD_READY;
}

static void sd_rescan(void)
{
    int n = fat_scan(files, FAT_MAX_FILES);
    nfiles = n < 0 ? 0 : n;
}

/* ---- printing ---- */
static void end_print(const char *l1, const char *l2)
{
    printing = 0; moving = homing = home_paused = dwelling = 0; owner = OWN_NONE;
    stepper_stop(); gcode_abort();
    hotend_off(); heat_src = HEAT_NONE; heating = 0;        /* every way a print can end switches the nozzle off */
    gcode_set_printing(0);
    menu_to_root();
    menu_message(l1, l2);
    idle_since = active = millis();
    beep();
}

static void mirror_busy(void) { menu_message("USB mirror is on", "Settings>USB mode"); }

static void start_print(int idx)
{
    if (msc_on) { mirror_busy(); return; }
    if (idx < 0 || idx >= nfiles || moving || heating || printing || gcode_is_halted()) {
        menu_message(gcode_is_halted() ? "Halted: M999" : "Busy", "Press any key"); return;
    }
    if (job_start(&files[idx], millis())) { menu_message("Empty file", "Press any key"); return; }
    gcode_set_printing(1);
    gcode_new_job();
    have_held = file_end = 0;
    printing = 1;
    if (heat_src == HEAT_MENU) heat_src = HEAT_PRINT;          /* pre-heated from the menu: the print now owns it (no 10 min idle off) */
}

static int is_heat_cmd(const char *l)
{
    while (*l == ' ' || *l == '\t') l++;
    return (l[0] == 'M' || l[0] == 'm') && l[1] == '1' && l[2] == '0' && (l[3] == '4' || l[3] == '9');
}

/* the owner of the nozzle target changes only when a line sets or clears it */
static void note_heat(const char *line, int src)
{
    if (!is_heat_cmd(line)) return;
    heat_src = hotend_target() ? src : HEAT_NONE;
}

/* the target went to 0 although someone still wanted heat: hotend.c tripped (fault) or the target ran out */
static void heat_lost(void)
{
    char e[96];
    const char *why = hotend_fault() ? hotend_fault() : "target expired";
    heat_src = HEAT_NONE;
    heating = 0;
    if (printing) { end_print("Heater off", why); return; }
    if (fil) { fil_prev_target = 0; fil_end("Heater off", why); return; }
    if (owner == OWN_USB && !moving) owner = OWN_NONE;
    snprintf(e, sizeof e, "error: heater off: %s", why); say(e);
    menu_message("Heater off", why); beep();
}

/* lines that may run while earlier moves are still queued; anything else waits for the machine to stop */
static int runs_queued(const char *l)
{
    static const char *const ok[] = { "G0", "G1", "G92", "M73", "M104", "M105", "M106", "M107", "M117", "M204", "M205", "M220", "M221", "M300" };
    while (*l == ' ') l++;
    if (!*l || *l == ';') return 1;
    for (unsigned k = 0; k < sizeof ok / sizeof ok[0]; k++) {
        size_t n = strlen(ok[k]);
        if (!strncmp(l, ok[k], n) && !(l[n] >= '0' && l[n] <= '9')) return 1;
    }
    return 0;
}

static void print_step(uint32_t now)
{
    char line[96], reply[96];
    (void)now;
    if (file_end) { if (!stepper_busy()) end_print("Print done", "Press any key"); return; }
    if (!have_held) {
        int r = job_line(held);
        if (r == 0) { file_end = 1; return; }
        if (r < 0) { end_print("SD read error", "Print stopped"); return; }
        have_held = 1;
    }
    if (stepper_busy() && !runs_queued(held)) return;
    have_held = 0;
    strcpy(line, held);
    job_note(line);
    int st = gcode_exec(line, reply);
    if (gcode_is_halted()) { end_print("Halted", "M999 over USB"); return; }
    if (!strncmp(reply, "error", 5)) {
        char l2[17];
        const char *l1 = "Print stopped";
        snprintf(l2, sizeof l2, "%s", strstr(reply, "limits") ? "Out of range" : "Check G-code");
        say(reply);
        if (strstr(reply, "not homed")) l1 = "Home first (G28)";
        else if (strstr(reply, "cold")) { l1 = "Nozzle too cold"; snprintf(l2, sizeof l2, "Min %d C", EXTRUDE_MIN_C); }
        else if (strstr(reply, "over the limit")) { l1 = "Temp over limit"; snprintf(l2, sizeof l2, "Max %d C", HOTEND_MAX_TARGET); }
        else if (strstr(reply, "heater refused")) { l1 = "Heater refused"; snprintf(l2, sizeof l2, "%s", hotend_fault() ? hotend_fault() : "No sensor value"); }
        else if (strstr(reply, "extruder move")) snprintf(l2, sizeof l2, "E move too long");
        end_print(l1, l2);
        return;
    }
    note_heat(line, HEAT_PRINT);
    if (st == GC_HEAT) { heating = 1; owner = OWN_MENU; return; }
    if (st == GC_TONE) { tone(gcode_tone_hz(), gcode_tone_ms()); return; }
    if (st == GC_PAUSE) { menu_pause(); beep(); return; }
    if (st == GC_DWELL) { moving = dwelling = 1; homing = 0; dwell_end = millis() + gcode_dwell_ms(); owner = OWN_MENU; return; }
    if (st == GC_HOME || gcode_arc_active()) { moving = 1; homing = st == GC_HOME; if (homing) homing_req = 7; owner = OWN_MENU; }
}

/* Leaving a submenu (or the Z offset screen) frees all motors; positions are no longer trusted, so homing is needed again. */
static void release_axes(uint32_t now)
{
    stepper_enable(0);
    gcode_forget(7);
    idle_since = now;
}

/* ---- menu actions ---- */
static void do_home(int mask)
{
    char r[96];
    const char *line = mask == 7 ? "G28" : mask == 1 ? "G28 X" : mask == 2 ? "G28 Y" : "G28 Z";
    int st = gcode_exec(line, r);
    if (st == 2) { moving = homing = 1; homing_req = mask & 4 ? 7u : (unsigned)mask; owner = OWN_MENU; }
    else menu_message(gcode_is_halted() ? "Halted: M999" : "Cannot home", "Press any key");
}

/* Z calibration: home everything, set the nozzle to the existing common Z-offset height, then free X/Y for manual
 * corner positioning. Legacy mode follows live edits; advanced mode holds Z still while each corner is recorded. */
static void do_zstart(int advanced)
{
    char r[96];
    if (moving || printing || homing) { menu_message("Busy", "Press any key"); return; }
    if (gcode_exec("G28", r) == 2) {
        moving = homing = 1; homing_req = 7u; owner = OWN_MENU;
        zpending = advanced ? 2 : 1;
    } else menu_message(gcode_is_halted() ? "Halted: M999" : "Cannot home", "Press any key");
}

static void do_jog(int arg)
{
    char r[96];
    int axis = arg >> 1;
    float step = axis == 2 ? 0.5f : axis == 3 ? E_JOG_MM : 1.0f;
    int st = gcode_jog(axis, arg & 1 ? step : -step, r);
    if (st) { moving = 1; homing = 0; owner = OWN_MENU; return; }
    if (!strncmp(r, "error", 5)) {
        if (strstr(r, "limits")) menu_message("Limit reached", "Press any key");
        else if (strstr(r, "not homed")) menu_message("Home axes first", "Control > Home");
        else if (strstr(r, "cold")) menu_message("Nozzle too cold", "Control > Heat");
        else if (strstr(r, "extruder move")) menu_message("E move too long", "Press any key");
        else menu_message("Halted: M999", "over USB");
    }
}

/* Control > Heat: arg = new target in C, 0 = off */
static void do_heat(int arg)
{
    if (!arg) { hotend_off(); heat_src = HEAT_NONE; return; }
    if (!hotend_set_target(arg, millis())) {
        hotend_off(); heat_src = HEAT_NONE;
        menu_message("Heater refused", hotend_fault() ? hotend_fault() : "No sensor value");
        return;
    }
    heat_src = HEAT_MENU;
}

/* ---- load / unload filament: heat, then move the extruder in short pieces until OK (or the backstop length) ---- */
static void fil_end(const char *l1, const char *l2)
{
    stepper_stop();
    fil = fil_heating = moving = 0; owner = OWN_NONE;
    /* the nozzle goes back to what it was before */
    if (fil_prev_target && !gcode_is_halted() && hotend_set_target(fil_prev_target, millis())) heat_src = fil_prev_src;
    else { hotend_off(); heat_src = HEAT_NONE; }
    menu_message(l1, l2);
    idle_since = active = millis();
    beep();
}

static void do_filament(int job)
{
    if (moving || heating || printing || homing || gcode_is_halted()) {
        menu_message(gcode_is_halted() ? "Halted: M999" : "Busy", "Press any key"); return;
    }
    fil_prev_target = hotend_target(); fil_prev_src = heat_src;
    int target = fil_prev_target >= EXTRUDE_MIN_C ? fil_prev_target : HEAT_PRESET_C;
    if (!hotend_set_target(target, millis())) {
        hotend_off(); heat_src = HEAT_NONE;
        menu_message("Heater refused", hotend_fault() ? hotend_fault() : "No sensor value");
        return;
    }
    heat_src = HEAT_MENU;
    fil = job; fil_heating = 1; fil_done_mm = 0;
    fil_push_mm = job == JOB_UNLOAD ? FIL_UNLOAD_PUSH_MM : 0;
}

static void fil_step(void)
{
    char r[96];
    int load = fil == JOB_LOAD, ok;
    if (gcode_is_halted()) { fil_end("Halted: M999", "over USB"); return; }
    if (fil_heating) {
        if (!hotend_at_target()) return;
        fil_heating = 0; beep();
    }
    if (fil_push_mm > 0) {
        ok = gcode_filament(fil_push_mm, FIL_LOAD_SPEED, r);
        fil_push_mm = 0;
    } else {
        if (fil_done_mm >= (load ? FIL_LOAD_MAX_MM : FIL_UNLOAD_MAX_MM)) { fil_end(load ? "Load stopped" : "Unload stopped", "Run again?"); return; }
        float mm = load ? FIL_LOAD_STEP_MM : FIL_UNLOAD_STEP_MM;
        fil_done_mm += mm;
        ok = gcode_filament(load ? mm : -mm, load ? FIL_LOAD_SPEED : FIL_UNLOAD_SPEED, r);
    }
    if (!ok) { fil_end(strstr(r, "cold") ? "Nozzle too cold" : "Extruder error", "Press any key"); return; }
    moving = 1; homing = 0; owner = OWN_MENU;
}

static void do_delete(int idx)
{
    if (msc_on) { mirror_busy(); return; }
    if (idx < 0 || idx >= nfiles || printing) return;
    int rc = fat_delete(&files[idx]);
    sd_rescan();
    menu_back();
    menu_message(rc ? "Delete failed" : "File deleted", "Press any key");
}

static void do_job_action(int act)
{
    if (fil) {
        if (act == ACT_CANCEL) fil_end(fil == JOB_LOAD ? "Load cancelled" : "Unload cancelled", "Press any key");
        else if (act == ACT_FIL_DONE && !fil_heating) fil_end(fil == JOB_LOAD ? "Filament loaded" : "Unload done", "Press any key");
        return;
    }
    if (printing) {
        if (act == ACT_CANCEL) end_print("Print cancelled", "Press any key");
        return;                                  /* the print menu has no Skip: only Resume and Cancel */
    }
    if (!homing) return;
    if (act == ACT_RESUME && home_paused) {
        unsigned left = homing_req & ~home_done();
        home_paused = 0;
        if (left) home_start(left); else { homing = moving = 0; }
    } else if (act == ACT_CANCEL) {
        stepper_stop(); gcode_forget(homing_req & ~home_done());
        homing = moving = home_paused = 0; owner = OWN_NONE; idle_since = millis();
    } else if (act == ACT_SKIP) {
        home_paused = 0;
        if (home_skip()) { homing = moving = 0; owner = OWN_NONE; idle_since = millis(); }
    }
}

/* ---- format SD ---- */
static int fmt_pct = -1;

static int fmt_tick(int pct)
{
    char l[17];
    wdt_kick(); usb_poll(); pump(millis());
    if (pct == fmt_pct) return 0;
    fmt_pct = pct;
    snprintf(l, sizeof l, "Writing %d%%", pct);
    status_screen("Format SD", "Do not power off", l, "");
    return 0;
}

static void do_format(void)
{
    if (msc_on) { mirror_busy(); return; }
    if (moving || heating || printing || homing) { menu_message("Busy", "Press any key"); return; }
    uint32_t n = sd_sectors();
    if (!sd_ready() || !n) { menu_message("SD size unknown", "Cannot format"); return; }
    nfiles = 0; sd_state = SD_ERROR; sd_err = 0;
    fmt_pct = -1;
    int rc = fat_format(&fio, n, fmt_tick);
    char l2[17];
    for (uint32_t t = millis(); millis() - t < 500u; ) wdt_kick();   /* let the card finish its internal programming */
    sd_mount();                                   /* look at the result the way a print would */
    if (rc == 0 && sd_state == SD_READY) menu_message("SD formatted", "Press any key");
    else {
        snprintf(l2, sizeof l2, rc ? "code %d" : "mount err %d", rc ? rc : sd_err);
        menu_message(rc == -1 ? "Card too small" : "Format failed", l2);
    }
    beep();
    idle_since = active = millis();
}

/* ---- SAM-BA: the chip's ROM loader (BOSSA). Needs the boot-from-flash bit set again afterwards ("Boot to Flash" in BOSSA).
 * While it runs there is no firmware, so nothing watches the heater: the heater is sent OFF first and the LPC keeps that
 * state across the reset, but do NOT power-cycle the printer in this mode with the extruder cable connected. */
static void do_samba(void)
{
    if (moving || heating || printing || homing) { menu_message("Busy", "Press any key"); return; }
    stepper_enable(0);
    hotend_off(); hotend_fan(1); heat_src = HEAT_NONE;
    for (uint32_t t = millis(); millis() - t < 800u; ) { wdt_kick(); usb_poll(); pump(millis()); }   /* let the OFF commands go out */
    status_screen("SAM-BA", "Use BOSSA now", "then Boot Flash", "");
    usb_detach();
    for (uint32_t t = millis(); millis() - t < 300u; ) wdt_kick();
    int rc = flash_enter_sam_ba();                /* only returns on failure */
    usb_init();
    char e[17]; snprintf(e, sizeof e, "code %d", rc);
    menu_message("SAM-BA failed", e);
}

/* ---- firmware update / revert from a file on the SD card ---- */
static uint32_t fw_lba[FW_MAX_SECTORS];

static void do_firmware(int kind)
{
    struct fat_entry e;
    struct fw_image img;
    if (msc_on) { mirror_busy(); return; }
    if (moving || heating || printing || homing) { menu_message("Busy", "Press any key"); return; }
    int temp = hotend_temp();                     /* nothing watches the heater while the chip is rewritten */
    if (hotend_target() || temp < 0 || temp > FW_MAX_NOZZLE_C) { menu_message("Nozzle not cold", "Heat off, wait"); return; }
    status_screen("Firmware", "Checking file...", "", "");
    sd_mount();
    if (sd_state != SD_READY) { menu_message("SD error", "Press any key"); return; }
    if (fat_find(kind == FW_UPDATE ? "davinci.bin" : "stock.bin", &e)) {
        menu_message("File not found", kind == FW_UPDATE ? "davinci.bin" : "stock.bin"); return;
    }
    int rc = fw_image_check(&e, kind, &img, wdt_kick);
    if (rc) { menu_message(rc == FW_ERR_READ ? "SD read error" : "Wrong file", "Nothing changed"); beep(); return; }
    int n = fat_sectors(&e, fw_lba, FW_MAX_SECTORS);
    if (n < 0) { menu_message("SD read error", "Nothing changed"); return; }

    stepper_enable(0);
    hotend_off(); hotend_fan(1); heat_src = HEAT_NONE;
    for (uint32_t t = millis(); millis() - t < 800u; ) { wdt_kick(); usb_poll(); pump(millis()); }   /* let the OFF commands go out */
    status_screen("Firmware", "Flashing...", "DO NOT POWER OFF", "Lamp will blink");
    lcd_backlight(1);
    usb_detach();
    struct flasher_job job = { fw_lba, (uint32_t)n, img.size, img.crc, sd_is_hc(), kind == FW_UPDATE };
    rc = flasher_run(&job);                       /* does not return once the flash has been touched */
    usb_init();
    hotend_fan(0);
    idle_since = active = millis();
    char l2[17]; snprintf(l2, sizeof l2, "code %d", rc);
    menu_message("Not flashed", l2);
    beep();
}

/* ---- settings in flash ---- */
static void settings_load(void)
{
    uint8_t rec[STORE_BYTES];
    struct settings v;
    flash_settings_read(rec, sizeof rec);
    if (!store_decode(rec, &v)) { v.usbmode = 0; menu_settings_set(&v); motion_set_k((float)v.la_k / 1000.0f); }       /* blank or damaged page: keep the defaults. Mirror mode never survives a reset: if it misbehaves, a power cycle recovers */
}

/* M501: only the linear-advance K comes back; the menu's own settings are not touched while the printer is in use */
static void settings_load_k(void)
{
    uint8_t rec[STORE_BYTES];
    struct settings v;
    flash_settings_read(rec, sizeof rec);
    motion_set_k(!store_decode(rec, &v) ? (float)v.la_k / 1000.0f : 0.0f);
}

static int settings_save(void)
{
    uint8_t rec[STORE_BYTES];
    struct settings v;
    menu_settings_get(&v);
    v.la_k = (int)(motion_get_k() * 1000.0f + 0.5f);
    store_encode(&v, rec);
    return flash_settings_write(rec, sizeof rec);
}

int main(void)
{
    board_init();
    int wdt = (RSTC->RSTC_SR & RSTC_SR_RSTTYP_Msk) >> RSTC_SR_RSTTYP_Pos == 2;
    PIOC->PIO_PER = 1u << 15; PIOC->PIO_SODR = 1u << 15; PIOC->PIO_OER = 1u << 15;
    /* Select the persisted nozzle protocol BEFORE the first heater-off frame is sent. */
    { uint8_t rec[STORE_BYTES]; struct settings v;
      flash_settings_read(rec, sizeof rec);
      if (!store_decode(rec, &v)) hotend_set_model(v.nozzle == SETTING_NOZZLE_JR_PRO); }
    hotend_init(millis(), wdt);
    pump(millis());                 /* heater-off goes out before anything slow */
    stepper_init();
    buttons_init();
    PIOA->PIO_PER = 1u << 25; PIOA->PIO_ODR = 1u << 25; PIOA->PIO_PUER = 1u << 25;  /* SD detect */
    lcd_init();
    usb_init();
    menu_init();
    settings_load();
    stepper_set_reverse(menu_motor_reverse());

    char line[96], reply[96], screen[4][17], shown[4][17] = {{0}};
    unsigned len = 0, ends = 0, changed_ms = 0;
    int have_line = 0, overflow = 0, was_open = 0, awake = 1, last_present = 0, settle = 0;
    uint32_t drawn = 0, t_end = 0, sd_change = 0, rev_at = 0, heat_refresh = 0, told = 0;
    unsigned rev_seen = menu_settings_rev(), rev_saved = rev_seen;
    idle_since = active = millis();

    for (;;) {
        wdt_kick();
        usb_poll();
        uint32_t now = millis();
        pump(now);

        /* SD card in / out */
        int present = sd_card_present();
        if (present != last_present) { last_present = present; sd_change = now; settle = 1; }
        if (settle && now - sd_change >= 300u) {
            settle = 0;
            if (present) sd_mount();
            else { sd_state = SD_NONE; nfiles = 0; if (printing) end_print("SD removed", "Print stopped"); menu_to_root(); }
        }

        /* USB mode: the PC sees the SD card as a drive while the setting is "mirror SD". Not while anything moves or prints:
         * a print reads the card itself, and two writers on one FAT would corrupt it. */
        {
            if (!menu_usb_mirror() || !present) mirror_off = 0;      /* toggled in Settings, or card changed: mirror is allowed again */
            int want = menu_usb_mirror() && !mirror_off && !printing && !moving && !heating && !homing && !fil && !zlive && !have_line && now > 3000u;
            if (replug_at) {                                          /* wait with the cable unplugged, everything else keeps running */
                if ((int32_t)(now - replug_at) >= 0) {
                    replug_at = 0;
                    usb_mode_end();
                    if (msc_on) { msc_reset(); menu_message("USB: SD mirror", "Eject on the PC"); }
                    else {
                        if (sd_card_present() && !settle) sd_mount();   /* the PC may have changed the files */
                        menu_message(mirror_off ? "USB: ejected" : "USB: G-code mode", mirror_off ? "G-code mode" : "Press any key");
                    }
                    beep();
                }
            } else if (want != msc_on) {
                msc_on = want;
                usb_mode_begin(want);
                replug_at = now + 400u;
            } else if (msc_on) {
                msc_media(sd_card_present() && !settle);
                /* serve the PC for up to 4 ms while a transfer runs (idle: one pass), the LPC link is read every 16th pass */
                uint32_t t0 = millis();
                for (int k = 0; ; k++) {
                    usb_poll(); msc_poll(); wdt_kick();
                    if ((k & 15) == 15) pump(millis());
                    if (msc_ejected()) { mirror_off = 1; break; }
                    if (!msc_busy() || millis() - t0 >= 4u) break;
                }
            }
        }

        /* USB host */
        int open = usb_port_open();
        if (open && !was_open) say("Davinci+ hacked 1.0: G-code over USB. HOME stops a USB move; M999 clears it.");
        if (!open && was_open && !printing && heat_src == HEAT_USB) {       /* host gone: no unattended USB-set heat */
            hotend_off(); heat_src = HEAT_NONE; heating = 0; if (!moving && owner == OWN_USB) owner = OWN_NONE;
        }
        if (!open && was_open && moving && owner == OWN_USB) { gcode_halt(); moving = homing = dwelling = 0; owner = OWN_NONE; }
        was_open = open;

        uint8_t c;
        while (!have_line && usb_read(&c)) {
            if (c == '\n' || c == '\r') {
                if (overflow) { say("error: line too long"); overflow = 0; len = 0; }
                else if (len) { line[len] = 0; len = 0; have_line = 1; }
            } else if (len < sizeof line - 1) line[len++] = (char)c;
            else overflow = 1;
        }

        /* UI state for the menu */
        struct ui_state st;
        ui_build(&st, now);
        menu_update(&st);
        if (zpositioning) {
            int common = menu_zoffset();
            gcode_set_zoffset((float)(common < 0 ? 0 : common) / 100.0f);
        } else {
            int zc[4]; float zf[4];
            menu_bed_offsets(zc);
            for (int k = 0; k < 4; k++) zf[k] = (float)zc[k] / 100.0f;
            gcode_set_bed_offsets(zf);
        }

        /* keys */
        int pressed, key = buttons_poll(now, &pressed), redraw = 0;
        if (key >= 0 && pressed) {
            beep();
            redraw = 1;
            if (awake) {                                 /* a press while dark only wakes */
                if ((moving || heating) && !homing && !printing && !zlive && !fil) {
                    if (key == KEY_HOME) {
                        if (heating) {                                   /* USB M109 wait: cancel the heating only */
                            hotend_off(); heat_src = HEAT_NONE; heating = 0;
                            say("error: heating stopped by HOME button");
                        } else {
                            if (owner == OWN_USB) { gcode_halt(); say("error: stopped by HOME button, send M999"); }
                            else stepper_stop();
                        }
                        gcode_abort(); moving = dwelling = 0; have_line = 0;
                        if (zpositioning) { zpositioning = 0; if (owner != OWN_USB) release_axes(now); }
                        owner = OWN_NONE; idle_since = now;
                    }
                } else if (menu_zcalibrate_active() && moving) {
                    /* A corner adjustment is a short Z jog. Wait for it to finish before accepting/backing out. */
                } else {
                    int arg, was_open_cancel = menu_cancel_open(), depth0 = menu_depth();
                    int old_zoff = menu_zoffset();
                    int act = menu_key(key, &arg);
                    if (menu_zcalibrate_active() && menu_zoffset() != old_zoff) {
                        char zr[96];
                        float dz = (float)(menu_zoffset() - old_zoff) / 100.0f;
                        if (gcode_jog(2, dz, zr)) { moving = 1; homing = 0; owner = OWN_MENU; }
                        else menu_message("Z limit reached", "Press any key");
                    }
                    if (menu_depth() < depth0 && !moving && !printing && !homing && !zlive && !fil) release_axes(now);   /* left a submenu */
                    if (homing && !printing && menu_cancel_open() && !was_open_cancel) { stepper_stop(); home_paused = 1; }
                    if (act == ACT_HOME) do_home(arg);
                    else if (act == ACT_JOG) do_jog(arg);
                    else if (act == ACT_PRINT) start_print(arg);
                    else if (act == ACT_DELETE) do_delete(arg);
                    else if (act == ACT_FORMAT) do_format();
                    else if (act == ACT_SAMBA) do_samba();
                    else if (act == ACT_UPDATE) do_firmware(FW_UPDATE);
                    else if (act == ACT_REVERT) do_firmware(FW_REVERT);
                    else if (act == ACT_ZSTART) do_zstart(arg);
                    else if (act == ACT_HEAT) do_heat(arg);
                    else if (act == ACT_LOAD) do_filament(JOB_LOAD);
                    else if (act == ACT_UNLOAD) do_filament(JOB_UNLOAD);
                    else if (act == ACT_MOTORDIR) { stepper_set_reverse(menu_motor_reverse()); release_axes(now); }
                    else if (act == ACT_ZDONE) { zlive = 0; release_axes(now); }
                    else if (act == ACT_RESUME || act == ACT_CANCEL || act == ACT_SKIP || act == ACT_FIL_DONE) do_job_action(act);
                }
            }
            active = millis();
        }
        /* changed settings are written to flash after a quiet moment, and never while something moves
         * (a flash write holds interrupts off for a few ms, which would glitch the stepper timer) */
        if (menu_settings_rev() != rev_seen) { rev_seen = menu_settings_rev(); rev_at = now; }
        if (rev_seen != rev_saved && now - rev_at >= 1500u && !moving && !printing && !homing && !fil && !zlive && !zpositioning) {
            rev_saved = rev_seen;
            if (settings_save()) {
                uint32_t d = flash_settings_diag(); char e[17];
                snprintf(e, sizeof e, "A%02X B%02X", (unsigned)(d & 0xFF), (unsigned)((d >> 8) & 0xFF));
                menu_message("Save failed", e);
            }
        }

        if (fil && !menu_cancel_open()) active = millis();         /* a running load / unload is not "idle" */

        /* nozzle target: keep it alive while someone owns it, switch it off when they are gone */
        if (heat_src == HEAT_MENU && millis() - active > HEAT_MENU_IDLE_MS) {      /* millis(): `active` may be newer than `now` */
            hotend_off(); heat_src = HEAT_NONE;
            if (fil) { fil_prev_target = 0; fil_end("Heater off", "Idle 10 min"); }
            else { menu_message("Heater off", "Idle 10 min"); beep(); }
        }
        if (gcode_is_halted()) { heat_src = HEAT_NONE; heating = 0; }       /* M112 / HOME stop: gcode_halt() already switched the heater off */
        if (heat_src != HEAT_NONE) {
            if (!hotend_target()) heat_lost();
            else if (now - heat_refresh >= 500u) { heat_refresh = now; hotend_set_target(hotend_target(), now); }
        }
        if (heating && hotend_at_target()) {                       /* the M109 wait is over */
            heating = 0; idle_since = now; redraw = 1;
            if (owner == OWN_USB) say(done_reply);
            if (printing) job_rebase(now);
            owner = OWN_NONE;
        }

        int mins = menu_timeout_min();
        awake = !mins || millis() - active < (uint32_t)mins * 60000u;
        lcd_backlight(awake);
        lamp_set(awake);

        /* an endstop changing during a plain move stops it (homing and print moves expect it) */
        if (moving && !homing && !printing && !fil && !zlive && !zpositioning && owner != OWN_NONE && now != t_end) {
            t_end = now;
            changed_ms = stepper_endstops() != ends ? changed_ms + 1 : 0;
            if (changed_ms >= 3) {
                stepper_stop(); gcode_abort(); gcode_forget(7); moving = dwelling = 0; have_line = 0; owner = OWN_NONE; idle_since = now;
                say("error: endstop changed, move stopped"); beep();
                menu_message("Endstop hit", "Move stopped");
            }
        }

        if (homing && !home_paused) {
            int h = home_tick(now);
            if (h) {
                int by_usb = owner == OWN_USB;
                homing = moving = 0; idle_since = now; redraw = 1; beep();
                if (owner == OWN_USB) { if (h > 0) say("ok"); else { snprintf(reply, 96, "error: %s", home_error()); say(reply); } }
                owner = OWN_NONE;
                if (h < 0) {
                    if (printing) end_print("Homing failed", home_error());
                    else menu_message("Homing failed", home_error());
                } else if (!printing && !by_usb && !zpending) { menu_message("Homed", "Press any key"); }
            }
        }

        if (zpending && !homing && !moving) {
            int mode = zpending;
            zpending = 0;
            if ((home_done() & 7u) == 7u) {
                stepper_release(3); gcode_forget(3);
                if (mode == 1) { zlive = 1; menu_zadjust(1); redraw = 1; }
                else {
                    float p[3]; char r[96];
                    int common = menu_zcalibrate_seed();
                    zpositioning = 1;
                    gcode_set_zoffset((float)(common < 0 ? 0 : common) / 100.0f);
                    gcode_position(p);
                    if (p[2] > 0.004f || p[2] < -0.004f) {
                        if (gcode_jog(2, -p[2], r)) { moving = 1; owner = OWN_MENU; }
                        else { zpositioning = 0; menu_message("Z limit reached", "Press any key"); }
                    } else { zpositioning = 0; zlive = 1; menu_zcalibrate_start(); redraw = 1; }
                }
            }
        }
        if (zpositioning && !moving) {
            zpositioning = 0;
            stepper_release(3);             /* XY remain free; Z remains held at the calibrated height */
            zlive = 1; menu_zcalibrate_start(); redraw = 1;
        }
        if (zlive && gcode_is_halted()) { zlive = 0; menu_zadjust(0); }
        if (zpositioning && gcode_is_halted()) zpositioning = 0;
        if (zlive && !menu_zcalibrate_active() && !moving) {
            float p[3]; char r[96];
            gcode_position(p);
            if (p[2] > 0.004f || p[2] < -0.004f) {
                if (gcode_jog(2, -p[2], r)) { moving = 1; homing = 0; owner = OWN_MENU; }
                else { zlive = 0; menu_zadjust(0); menu_message("Z limit reached", "Press any key"); }
            }
        }

        /* keep a waiting USB host informed; M155 auto-report */
        {
            int wait = owner == OWN_USB && (moving || heating), every = wait ? 2000 : gcode_autotemp_s() * 1000;
            if (every && usb_port_open() && now - told >= (uint32_t)every) {
                told = now;
                if (wait && !heating) say("echo:busy: processing");
                else { snprintf(reply, 96, "T:%d /%d", hotend_temp(), hotend_target()); say(reply); }
            }
        }
        if (dwelling && (int32_t)(now - dwell_end) >= 0) dwelling = 0;
        if (moving && !homing && !dwelling && !menu_cancel_open() && stepper_room() && !gcode_continue() && !stepper_busy()) {
            moving = 0; idle_since = now; redraw = 1;
            if (owner == OWN_USB) say(done_reply);
            owner = OWN_NONE;
        }

        /* next USB line */
        if (have_line && !gcode_receive(line, reply)) { have_line = 0; say(reply); }
        if (have_line) {
            int query = !strncmp(line, "M112", 4) || !strncmp(line, "M105", 4) || !strncmp(line, "M114", 4) || !strncmp(line, "M119", 4);
            if (menu_usb_mirror()) { have_line = 0; say("error: USB is a drive (mirror SD mode), change it in Settings"); }
            else if (printing && !query) { have_line = 0; say("error: busy printing"); }
            else if (fil && !query) { have_line = 0; say("error: busy, filament load / unload"); }
            else if (zlive && strncmp(line, "M112", 4)) { have_line = 0; say("error: busy, Z offset screen is open"); }
            else if ((!moving && (!heating || query)) || (fil && query) || !strncmp(line, "M112", 4)) {   /* during an M109 wait only the queries run */
                have_line = 0;
                ends = stepper_endstops(); changed_ms = 0;
                int started = gcode_exec(line, reply);
                if (started == GC_TONE) tone(gcode_tone_hz(), gcode_tone_ms());   /* then falls through to the plain "ok" reply */
                if (started == GC_HEAT) { heating = 1; owner = OWN_USB; strcpy(done_reply, reply); note_heat(line, HEAT_USB); }
                else if (started == GC_DWELL) { moving = dwelling = 1; homing = 0; dwell_end = now + gcode_dwell_ms(); owner = OWN_USB; strcpy(done_reply, reply); }
                else if (started == GC_MOVE || started == GC_HOME) { moving = 1; homing = started == 2; if (homing) homing_req = 7; owner = OWN_USB; strcpy(done_reply, reply); }
                else if (started == GC_SAVE) say(settings_save() ? "error: flash write failed" : "echo:Settings Stored\r\nok");
                else if (started == GC_LOAD) { settings_load_k(); say("echo:Settings Retrieved\r\nok"); }
                else {
                    note_heat(line, HEAT_USB);
                    say(reply);
                    if (!strncmp(reply, "error", 5)) say("ok");      /* hosts wait for ok after an error too */
                    if (!strncmp(line, "M112", 4)) { moving = homing = 0; heating = 0; heat_src = HEAT_NONE; owner = OWN_NONE; if (printing) end_print("Halted", "M999 over USB"); }
                }
                idle_since = now; redraw = 1;
            }
        }

        /* next print line: not while a move runs, the nozzle is being waited for, the cancel menu is open, or homing is paused */
        if (printing && !moving && !heating && !menu_cancel_open() && stepper_room()) { print_step(now); idle_since = now; }

        if (fil && !moving && !menu_cancel_open()) fil_step();
        if (fil) idle_since = now;

        if (zlive) idle_since = now;                         /* Z stays energised while it is being set */
        if (!moving && !heating && !printing && now - idle_since > MOTOR_IDLE_MS) { stepper_enable(0); gcode_forget(7); idle_since = now; }   /* keep motors cool */

        if (redraw || now - drawn >= 500u) {
            drawn = now;
            menu_update(&st);
            menu_render(screen);
            if (memcmp(screen, shown, sizeof screen)) { memcpy(shown, screen, sizeof screen); lcd_show(screen); }
        }
    }
}
