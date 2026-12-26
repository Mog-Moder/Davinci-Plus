#include <stdio.h>
#include <string.h>
#include "config.h"
#include "menu.h"

enum { K_SUB, K_FIL, K_TEXT, K_TIMEOUT, K_USBMODE, K_NOZZLE, K_ZOFF, K_ZADV, K_RESET, K_FILES, K_FILE, K_FNAME, K_PRINT, K_DELETE, K_HOMEAX, K_JOG, K_FORMAT, K_SAMBA, K_HEAT, K_MOTORDIR, K_FWFILE };
struct menu;
struct item { const char *label; int kind; const struct menu *sub; int arg; };
struct menu { const char *title; const struct item *it; int n; int dyn; };   /* dyn 1 = the SD file list, 2 = one file */
#define MENU(name, title, dyn) static const struct menu name = { title, name##_i, sizeof name##_i / sizeof name##_i[0], dyn }

static const struct item fw_i[] = { {"Ver: hacked 1.0", K_TEXT, 0, 0}, {"Update from SD", K_FWFILE, 0, ACT_UPDATE},
    {"Revert from SD", K_FWFILE, 0, ACT_REVERT}, {"Reboot SAM-BA", K_SAMBA, 0, 0} };
MENU(fw, "Firmware", 0);
static const struct item mdir_i[] = { {"X", K_MOTORDIR, 0, 0}, {"Y", K_MOTORDIR, 0, 1}, {"Z", K_MOTORDIR, 0, 2}, {"Extruder", K_MOTORDIR, 0, 3} };
MENU(mdir, "Motor dir", 0);
static const struct item set_i[] = { {"Light", K_TIMEOUT, 0, 0}, {"USB", K_USBMODE, 0, 0},
    {"ZOffset", K_ZOFF, 0, 0}, {"Adv Z-offset", K_ZADV, 0, 0}, {"Firmware", K_SUB, &fw, 0}, {"Format SD", K_FORMAT, 0, 0},
    {"Motor dir", K_SUB, &mdir, 0}, {"Factory reset", K_RESET, 0, 0}, {"Nozzle", K_NOZZLE, 0, 0} };
MENU(set, "Settings", 0);
static const struct item homeax_i[] = { {"Home all", K_HOMEAX, 0, 7}, {"Home X", K_HOMEAX, 0, 1},
    {"Home Y", K_HOMEAX, 0, 2}, {"Home Z (+XY)", K_HOMEAX, 0, 4} };
MENU(homeax, "Home axis", 0);
static const struct item jog_i[] = { {"X axis", K_JOG, 0, 0}, {"Y axis", K_JOG, 0, 1}, {"Z axis", K_JOG, 0, 2}, {"Extruder", K_JOG, 0, 3} };
MENU(jog, "Jog", 0);
static const struct item ctl_i[] = { {"Home axis", K_SUB, &homeax, 0}, {"Jog", K_SUB, &jog, 0}, {"Heat", K_HEAT, 0, 0},
    {"Load filament", K_FIL, 0, ACT_LOAD}, {"Unload filament", K_FIL, 0, ACT_UNLOAD} };
MENU(ctl, "Control", 0);
static const struct item about_i[] = { {"Credits:", K_TEXT, 0, 0}, {"Claude, Morgan", K_TEXT, 0, 0}, {"GitHub: later", K_TEXT, 0, 0} };
MENU(about, "About", 0);
static const struct item files_i[] = { {0, K_FILE, 0, 0} };
MENU(files, "SD files", 1);
static const struct item file_i[] = { {0, K_FNAME, 0, 0}, {"Print", K_PRINT, 0, 0}, {"Delete", K_DELETE, 0, 0} };
MENU(file, "File", 2);
static const struct item root_i[] = { {"Print from SD", K_FILES, 0, 0}, {"Settings", K_SUB, &set, 0},
    {"Control", K_SUB, &ctl, 0}, {"About", K_SUB, &about, 0} };
MENU(root, "Davinci+", 0);

enum { P_NONE, P_MSG, P_CONFIRM };
static const int timeouts[SETTING_TMO_COUNT] = { 1, 5, 15, 30, 0 };   /* minutes, 0 = never */
static const struct menu *stack[6];
static int sel[6], top[6], depth, tmo, usbmode, nozzle, nozzle_boot, zoff, zsaved, corner[4], ctmp[4], mrev, popup, curfile, cancel_open, csel, confirm_act, zlive, zcorner;
static unsigned rev;
static char msg[3][17];
static struct ui_state S;

static void defaults(void) { tmo = SETTING_TMO_DEFAULT; usbmode = 0; zoff = 0; mrev = 0; for (int k = 0; k < 4; k++) corner[k] = 0; }
void menu_init(void) { defaults(); nozzle = nozzle_boot = SETTING_NOZZLE_JR; depth = 0; popup = P_NONE; cancel_open = 0; stack[0] = &root; sel[0] = top[0] = 0; memset(&S, 0, sizeof S); S.temp = -1; S.eta_s = -1; }
int  menu_depth(void) { return depth; }
void menu_to_root(void) { depth = 0; popup = P_NONE; if (zlive == 2) zoff = zsaved; zlive = 0; }
int  menu_zadjust_active(void) { return zlive; }
void menu_zadjust(int on)
{
    if (!on && zlive == 2) zoff = zsaved;
    zlive = on ? 1 : 0;
    if (on) {
        int changed = 0;
        popup = P_NONE;
        if (zoff < 0) { zoff = 0; changed = 1; }
        for (int k = 0; k < 4; k++) {
            if (corner[k] != zoff) changed = 1;
            corner[k] = zoff;
        }
        if (changed) rev++;
    }
}
void menu_zcalibrate_start(void) { zsaved = zoff; zlive = 2; zcorner = 0; zoff = corner[0] < 0 ? 0 : corner[0]; for (int k = 0; k < 4; k++) ctmp[k] = corner[k]; popup = P_NONE; }
int  menu_zcalibrate_seed(void) { return corner[0] < 0 ? 0 : corner[0]; }
int menu_zcalibrate_active(void) { return zlive == 2; }
void menu_bed_offsets(int out[4]) { for (int k = 0; k < 4; k++) out[k] = corner[k]; }
void menu_back(void) { if (depth) depth--; }
void menu_update(const struct ui_state *s) { S = *s; if (!S.job) cancel_open = 0; }
int  menu_cancel_open(void) { return cancel_open; }
void menu_pause(void) { if (S.job == JOB_PRINT) { cancel_open = 1; csel = 0; popup = P_NONE; } }
int  menu_timeout_min(void) { return timeouts[tmo]; }
int  menu_usb_mirror(void) { return usbmode; }
int  menu_nozzle_model(void) { return nozzle; }
int  menu_zoffset(void) { return zoff; }
unsigned menu_motor_reverse(void) { return (unsigned)mrev; }
unsigned menu_settings_rev(void) { return rev; }
void menu_settings_get(struct settings *o) { o->tmo = tmo; o->usbmode = usbmode; o->zoff = zoff; o->rev = mrev; o->nozzle = nozzle; for (int k = 0; k < 4; k++) o->corner[k] = corner[k]; }
void menu_settings_set(const struct settings *i)
{
    if (i->tmo >= 0 && i->tmo < SETTING_TMO_COUNT) tmo = i->tmo;
    usbmode = i->usbmode ? 1 : 0;
    mrev = i->rev & 15;
    nozzle = i->nozzle == SETTING_NOZZLE_JR_PRO ? SETTING_NOZZLE_JR_PRO : SETTING_NOZZLE_JR;
    nozzle_boot = nozzle;                                     /* loaded at boot: what the heater code is using */
    zoff = i->zoff > SETTING_ZOFF_MAX ? SETTING_ZOFF_MAX : i->zoff < -SETTING_ZOFF_MAX ? -SETTING_ZOFF_MAX : i->zoff;
    for (int k = 0; k < 4; k++) corner[k] = i->corner[k] < -SETTING_ZOFF_MAX ? -SETTING_ZOFF_MAX : i->corner[k] > SETTING_ZOFF_MAX ? SETTING_ZOFF_MAX : i->corner[k];
}

void menu_message(const char *l1, const char *l2)
{
    snprintf(msg[0], sizeof msg[0], "%s", l1);
    msg[1][0] = 0;
    snprintf(msg[2], sizeof msg[2], "%s", l2 ? l2 : "");
    popup = P_MSG;
}

static void confirm(const char *l1, const char *l2, int act)
{
    snprintf(msg[0], sizeof msg[0], "%s", l1);
    snprintf(msg[1], sizeof msg[1], "%s", l2);
    snprintf(msg[2], sizeof msg[2], "OK=yes HOME=no");
    popup = P_CONFIRM; confirm_act = act;
}

static int count(const struct menu *m) { return m->dyn == 1 ? S.nfiles : m->n; }
static const struct item *item_at(const struct menu *m, int i) { return &m->it[m->dyn == 1 ? 0 : i]; }

static const char *label_at(const struct menu *m, int i)
{
    const struct item *it = item_at(m, i);
    if (m->dyn == 1) return S.file ? S.file(i) : "";
    if (it->kind == K_FNAME) return S.file ? S.file(curfile) : "";
    return it->label;
}

static void clamp_view(void)
{
    int n = count(stack[depth]);
    if (sel[depth] >= n) sel[depth] = n ? n - 1 : 0;
    if (sel[depth] < top[depth]) top[depth] = sel[depth];
    if (sel[depth] > top[depth] + 2) top[depth] = sel[depth] - 2;
    if (top[depth] < 0) top[depth] = 0;
}

static void push(const struct menu *m, int first) { if (depth < 5) { depth++; stack[depth] = m; sel[depth] = first; top[depth] = 0; clamp_view(); } }

static int toggle_motor(int axis)
{
    mrev ^= 1 << axis; rev++;
    if (axis < 3 && (mrev & (1 << axis))) menu_message("Watch homing!", "HOME can stop it");
    return ACT_MOTORDIR;
}

static int cancel_items(void) { return S.job == JOB_HOME ? 3 : 2; }   /* Resume / Cancel. Homing also has Skip (this axis). */

static int job_key(int key, int *arg)
{
    (void)arg;
    if (!cancel_open) {
        if (key == KEY_HOME) { cancel_open = 1; csel = 0; }
        if (key == KEY_OK && (S.job == JOB_LOAD || S.job == JOB_UNLOAD)) return ACT_FIL_DONE;
        return ACT_NONE;
    }
    int n = cancel_items();
    if (key == KEY_UP) csel = (csel + n - 1) % n;
    if (key == KEY_DOWN) csel = (csel + 1) % n;
    if (key == KEY_HOME) { cancel_open = 0; return ACT_RESUME; }
    if (key == KEY_OK) { cancel_open = 0; return csel == 0 ? ACT_RESUME : csel == 1 ? ACT_CANCEL : ACT_SKIP; }
    return ACT_NONE;
}

/* Control > Heat: left/right change the target in 5 C steps (off below 30 C), OK switches between off and the preset. */
static int heat_step(int cur, int d)
{
    if (d > 0) return cur <= 0 ? HEAT_PRESET_C : cur + 5 > HOTEND_MAX_TARGET ? HOTEND_MAX_TARGET : cur + 5;
    return cur - 5 < 30 ? 0 : cur - 5;
}

int menu_key(int key, int *arg)
{
    *arg = 0;
    if (S.job) return job_key(key, arg);
    if (popup == P_CONFIRM) {
        popup = P_NONE;
        if (key == KEY_OK) { *arg = confirm_act == ACT_DELETE ? curfile : 0; return confirm_act; }
        return ACT_NONE;
    }
    if (popup) { popup = P_NONE; return ACT_NONE; }

    if (zlive) {
        int step = key == KEY_LEFT ? -5 : key == KEY_RIGHT ? 5 : key == KEY_DOWN ? -25 : key == KEY_UP ? 25 : 0;
        int old = zoff;
        zoff += step;
        if (zoff > SETTING_ZOFF_MAX) zoff = SETTING_ZOFF_MAX;
        if (zoff < 0) zoff = 0;
        if (zoff != old) {
            if (zlive == 1) { rev++; for (int k = 0; k < 4; k++) corner[k] = zoff; }   /* calibration jogs are staged, not saved */
        }
        if (zlive == 2 && key == KEY_OK) {
            ctmp[zcorner] = zoff;                                   /* staged: nothing is kept unless all four corners are done */
            if (++zcorner >= 4) { for (int k = 0; k < 4; k++) corner[k] = ctmp[k]; rev++; zlive = 0; zoff = zsaved; return ACT_ZDONE; }
            return ACT_NONE;
        }
        if (key == KEY_HOME) {
            if (zlive == 2 && zcorner > 0) { zcorner--; return ACT_NONE; }
            if (zlive == 2) zoff = zsaved;
            zlive = 0; return ACT_ZDONE;
        }
        return ACT_NONE;
    }
    const struct menu *m = stack[depth];
    int n = count(m), d = key == KEY_RIGHT ? 1 : key == KEY_LEFT ? -1 : 0, act = ACT_NONE;
    const struct item *it = n ? item_at(m, sel[depth]) : 0;
    if (key == KEY_UP && n)   sel[depth] = (sel[depth] + n - 1) % n;
    if (key == KEY_DOWN && n) sel[depth] = (sel[depth] + 1) % n;
    if (key == KEY_HOME && depth) depth--;
    if (it && d) {
        if (it->kind == K_TIMEOUT) { tmo = (tmo + SETTING_TMO_COUNT + d) % SETTING_TMO_COUNT; rev++; }
        if (it->kind == K_USBMODE) { usbmode ^= 1; rev++; }
        if (it->kind == K_NOZZLE) { nozzle ^= 1; rev++; }
        if (it->kind == K_MOTORDIR) act = toggle_motor(it->arg);
        if (it->kind == K_JOG) { act = ACT_JOG; *arg = it->arg * 2 + (d > 0); }
        if (it->kind == K_HEAT) { int t = heat_step(S.heat_target, d); if (t != S.heat_target) { act = ACT_HEAT; *arg = t; } }
    }
    if (it && key == KEY_OK) {
        switch (it->kind) {
        case K_SUB: push(it->sub, 0); break;
        case K_FIL: act = it->arg; break;
        case K_RESET:
            if (mrev) act = ACT_MOTORDIR;
            defaults(); rev++; menu_message("Settings reset", "Press any key"); break;
        case K_FORMAT:
            if (S.sd == SD_NONE) menu_message("No SD card", "Press any key");
            else if (S.sd == SD_ERROR && S.sd_err < 100) { char e[17]; snprintf(e, sizeof e, "SD err %d", S.sd_err & 255); menu_message(e, "Press any key"); }
            else confirm("Format SD card?", "ERASES ALL DATA", ACT_FORMAT);
            break;
        case K_FWFILE:
            if (S.sd == SD_NONE) menu_message("No SD card", "Press any key");
            else if (it->arg == ACT_UPDATE) confirm("Update firmware?", "davinci.bin", ACT_UPDATE);
            else confirm("Revert to stock?", "stock.bin", ACT_REVERT);
            break;
        case K_SAMBA: confirm("Enter SAM-BA?", "No heat control!", ACT_SAMBA); break;
        case K_FILES:
            if (S.sd == SD_NONE) menu_message("No SD card", "Press any key");
            else if (S.sd == SD_ERROR && S.sd_err >= 102 && S.sd_err <= 105) menu_message("Not FAT16/32", "Settings>Format");
            else if (S.sd == SD_ERROR) { char e[17]; snprintf(e, sizeof e, "SD err %d", S.sd_err & 255); menu_message(e, "Press any key"); }
            else if (!S.nfiles) menu_message("No .gcode files", "in the SD root");
            else push(&files, 0);
            break;
        case K_FILE: curfile = sel[depth]; push(&file, 1); break;
        case K_PRINT: act = ACT_PRINT; *arg = curfile; break;
        case K_DELETE: confirm("Delete file?", "", ACT_DELETE); break;
        case K_HOMEAX: act = ACT_HOME; *arg = it->arg; break;
        case K_MOTORDIR: act = toggle_motor(it->arg); break;
        case K_ZOFF: act = ACT_ZSTART; *arg = 0; break;
        case K_ZADV: act = ACT_ZSTART; *arg = 1; break;
        case K_HEAT: act = ACT_HEAT; *arg = S.heat_target ? 0 : HEAT_PRESET_C; break;
        default: break;
        }
    }
    clamp_view();
    return act;
}

static void put(char *row, int col, const char *s) { while (*s && col < 16) row[col++] = *s++; }

static void tenths(char *out, size_t n, int v) { snprintf(out, n, "%s%d.%d", v < 0 ? "-" : "", (v < 0 ? -v : v) / 10, (v < 0 ? -v : v) % 10); }

static void top_row(char out[4][17], const char *title)
{
    char buf[24];
    if (S.temp < 0) strcpy(buf, "--C"); else snprintf(buf, sizeof buf, "%dC", S.temp > 999 ? 999 : S.temp);
    int start = 13 - (int)strlen(buf), w = start - 1;     /* the title stops one column short of the temperature */
    char t[17];
    snprintf(t, sizeof t, "%.*s", w < 0 ? 0 : w, title);
    put(out[0], 0, t);
    put(out[0], start, buf);
    if (S.usb) out[0][14] = GLYPH_USB;
    if (S.sd == SD_READY) out[0][15] = GLYPH_SD;
    else if (S.sd == SD_ERROR) out[0][15] = '!';
}

static void eta_text(char *out, size_t n, long s)
{
    if (s < 0) snprintf(out, n, "Left --");
    else if (s >= 3600) snprintf(out, n, "Left %ldh%02ldm", s / 3600, s % 3600 / 60);
    else snprintf(out, n, "Left %ldm%02lds", s / 60, s % 60);
}

static void render_job(char out[4][17])
{
    char buf[24];
    top_row(out, S.job == JOB_PRINT ? (S.job_title ? S.job_title : "Printing") : S.job == JOB_LOAD ? "Load" : S.job == JOB_UNLOAD ? "Unload" : "Homing");
    if (cancel_open) {
        static const char *const names[3] = { "Resume", "Cancel", "Skip" };
        for (int i = 0; i < cancel_items(); i++) { if (i == csel) out[i + 1][0] = '>'; put(out[i + 1], 1, names[i]); }
        return;
    }
    if (S.job != JOB_HOME && S.heat_wait > 0) {                   /* waiting for the nozzle before the job goes on */
        put(out[1], 0, "Heating nozzle");
        snprintf(buf, sizeof buf, "%d / %dC", S.temp < 0 ? 0 : S.temp, S.heat_wait); put(out[2], 0, buf);
        put(out[3], 0, "HOME = cancel");
    } else if (S.job == JOB_PRINT) {
        if (S.layers > 0) snprintf(buf, sizeof buf, "Layer %d/%d", S.layer, S.layers);
        else if (S.layer > 0) snprintf(buf, sizeof buf, "Layer %d", S.layer);
        else snprintf(buf, sizeof buf, "Layer --");
        put(out[1], 0, buf);
        snprintf(buf, sizeof buf, "Done %d%%", S.pct); put(out[2], 0, buf);
        eta_text(buf, sizeof buf, S.eta_s); put(out[3], 0, buf);
    } else if (S.job == JOB_LOAD || S.job == JOB_UNLOAD) {
        put(out[1], 0, S.job == JOB_LOAD ? "Insert filament" : "Pull gently");
        put(out[2], 0, S.job == JOB_LOAD ? "OK when it oozes" : "OK when it's out");
        put(out[3], 0, "HOME = cancel");
    } else {
        put(out[1], 0, "Homing axes...");
        put(out[3], 0, "HOME = cancel");
    }
}

void menu_status_screen(char out[4][17], const char *title, const char *a, const char *b, const char *c)
{
    for (int r = 0; r < 4; r++) { memset(out[r], ' ', 16); out[r][16] = 0; }
    top_row(out, title);
    put(out[1], 0, a); put(out[2], 0, b); put(out[3], 0, c);
}

static void render_zadjust(char out[4][17])
{
    static const char *where[4] = { "Bottom L", "Bottom R", "Top Right", "Top Left" };
    char a[24], b[24];
    snprintf(a, sizeof a, "Offset: %c%d.%02d", zoff < 0 ? '-' : '+', (zoff < 0 ? -zoff : zoff) / 100, (zoff < 0 ? -zoff : zoff) % 100);
    snprintf(b, sizeof b, "L/R .05 U/D .25");
    if (zlive == 2) menu_status_screen(out, where[zcorner], a, b, "OK next HOME<-");
    else menu_status_screen(out, "Z offset", a, b, "HOME = done");
}

void menu_render(char out[4][17])
{
    for (int r = 0; r < 4; r++) { memset(out[r], ' ', 16); out[r][16] = 0; }
    if (S.job) { render_job(out); return; }
    if (zlive && !popup) { render_zadjust(out); return; }
    const struct menu *m = stack[depth];
    top_row(out, m->dyn == 2 ? (S.file ? S.file(curfile) : "") : m->title);
    if (popup) { for (int r = 0; r < 3; r++) put(out[r + 1], 0, msg[r]); return; }
    int n = count(m);
    for (int r = 0; r < 3 && top[depth] + r < n; r++) {
        int i = top[depth] + r;
        const struct item *it = item_at(m, i);
        char buf[32];
        if (i == sel[depth]) out[r + 1][0] = '>';
        if (it->kind == K_TIMEOUT && timeouts[tmo]) snprintf(buf, sizeof buf, "%s <%dm>", it->label, timeouts[tmo]);
        else if (it->kind == K_TIMEOUT) snprintf(buf, sizeof buf, "%s <never>", it->label);
        else if (it->kind == K_USBMODE) snprintf(buf, sizeof buf, "%s <%s>", it->label, usbmode ? "mirror SD" : "gcode");
        else if (it->kind == K_NOZZLE) snprintf(buf, sizeof buf, "%s <%s%s>", it->label, nozzle ? "Pro" : "Jr", nozzle != nozzle_boot ? "*" : "");
        else if (it->kind == K_MOTORDIR) snprintf(buf, sizeof buf, "%s <%s>", it->label, (mrev >> it->arg) & 1 ? "rev" : "norm");
        else if (it->kind == K_HEAT && S.heat_target) snprintf(buf, sizeof buf, "%s <%dC>", it->label, S.heat_target);
        else if (it->kind == K_HEAT) snprintf(buf, sizeof buf, "%s <off>", it->label);
        else if (it->kind == K_JOG) { char v[16]; tenths(v, sizeof v, S.pos10[it->arg]); snprintf(buf, sizeof buf, "%s <%s>", it->label, v); }
        else snprintf(buf, sizeof buf, "%s", label_at(m, i));
        put(out[r + 1], 1, buf);
    }
}
