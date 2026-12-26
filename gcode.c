/* Marlin-style G-code: motion, arcs, retraction, speed/flow/acceleration/jerk overrides, homing, nozzle heating, fan,
 * host protocol (line numbers, checksums, capability report). No heated bed (the printer has none): bed commands are accepted and ignored.
 * Extruder moves are refused while the nozzle is below EXTRUDE_MIN_C; heating is refused above HOTEND_MAX_TARGET (config.h). */
#include <ctype.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "board.h"
#include "config.h"
#include "gcode.h"
#include "home.h"
#include "hotend.h"
#include "motion.h"
#include "stepper.h"

static const float bed[3] = { BED_X_MM, BED_Y_MM, BED_Z_MM };
static const float max_move[3] = { 10.0f, 10.0f, 5.0f };  /* unhomed: stay this close to the start point */
static int relative, emode, halted, lenient;   /* emode: 0 = extruder follows G90/G91, 1 = M82 absolute, 2 = M83 relative */
static float feed = 20.0f;   /* mm/s */
static float unit = 1.0f, speed_pct = 100.0f, flow_pct = 100.0f;
static float g92_off[3];     /* G92 workspace shift, mm: machine position = file position + g92_off (+ interpolated bed offset on Z). */
static float e_log, e_carry;                 /* extruder position as the file sees it (mm); unsent fraction of a step */
static float retract_mm = RETRACT_MM, retract_speed = RETRACT_SPEED;
static int retracted, autotemp, progress = -1;
static long time_left = -1, line_no;
static uint32_t dwell;
static char message[17];
static uint32_t tone_hz, tone_ms;   /* M300 */
static struct { int n, i, have; float cx, cy, r, a0, sweep, z0, z1, e0, e1, speed; } arc;

uint32_t gcode_dwell_ms(void) { return dwell; }
int  gcode_autotemp_s(void) { return autotemp; }
int  gcode_progress(void) { return progress; }
long gcode_time_left(void) { return time_left; }
const char *gcode_message(void) { return message; }
uint32_t gcode_tone_hz(void) { return tone_hz; }
uint32_t gcode_tone_ms(void) { return tone_ms; }

void gcode_new_job(void)
{
    relative = emode = retracted = 0; unit = 1.0f; speed_pct = flow_pct = 100.0f; feed = 20.0f;
    e_log = e_carry = 0; arc.n = 0; g92_off[0] = g92_off[1] = g92_off[2] = 0; progress = -1; time_left = -1; message[0] = 0;
    retract_mm = RETRACT_MM; retract_speed = RETRACT_SPEED;
    motion_defaults();
}
static float zcorner[4];
static int32_t ref[AXES];    /* centre of the unhomed window, steps */

void gcode_set_zoffset(float mm) { for (int k = 0; k < 4; k++) zcorner[k] = mm; }
void gcode_set_bed_offsets(const float mm[4]) { for (int k = 0; k < 4; k++) zcorner[k] = mm[k]; }
float gcode_zoffset(void) { return zcorner[0]; }

static float bed_offset(float x, float y)
{
    float u = (x - Z_CAL_INSET_MM) / (BED_X_MM - 2 * Z_CAL_INSET_MM), v = (y - Z_CAL_INSET_MM) / (BED_Y_MM - 2 * Z_CAL_INSET_MM);
    if (u < 0) u = 0;
    if (u > 1) u = 1;
    if (v < 0) v = 0;
    if (v > 1) v = 1;
    return zcorner[0] * (1-u) * (1-v) + zcorner[1] * u * (1-v)
         + zcorner[3] * (1-u) * v + zcorner[2] * u * v;
}
void gcode_set_printing(int on) { lenient = on; }

void gcode_forget(unsigned axes)
{
    int32_t pos[AXES];
    stepper_position(pos);
    home_forget(axes);
    for (int k = 0; k < AXES; k++) if (axes & (1u << k)) ref[k] = pos[k];
    for (int k = 0; k < 3; k++) if (axes & (1u << k)) g92_off[k] = 0;   /* position is no longer trusted, so a shift of it means nothing */
}

int gcode_is_halted(void) { return halted; }
void gcode_halt(void) { arc.n = 0; stepper_stop(); stepper_enable(0); hotend_off(); halted = 1; gcode_forget(7); }

void gcode_position(float mm[3])
{
    int32_t pos[AXES];
    stepper_position(pos);
    for (int k = 0; k < 3; k++) mm[k] = (float)pos[k] / motion_spm[k] - g92_off[k];
    mm[2] -= bed_offset(mm[0], mm[1]);
}

float gcode_e_position(void) { return e_log; }

static void limit(float *to, float val, float top) { if (val > 0) *to = val > top ? top : val; }

static int e_relative(void) { return emode == 2 || (emode == 0 && relative); }

/* Decimal number with optional exponent, or nan / inf (no hex). Much smaller than strtof. */
static float number(const char *s, const char **end)
{
    const char *p = s;
    uint32_t m = 0;
    int scale = 0, digits = 0, dot = 0, neg;
    while (*p == ' ' || *p == '\t') p++;
    neg = *p == '-';
    if (*p == '-' || *p == '+') p++;
    int c = toupper((unsigned char)p[0]);
    if ((c == 'N' && toupper((unsigned char)p[1]) == 'A' && toupper((unsigned char)p[2]) == 'N') ||
        (c == 'I' && toupper((unsigned char)p[1]) == 'N' && toupper((unsigned char)p[2]) == 'F')) {
        *end = p + 3;                     /* passed on so the range checks reject it */
        return c == 'N' ? NAN : neg ? -INFINITY : INFINITY;
    }
    for (;; p++) {
        if (*p == '.' && !dot) { dot = 1; continue; }
        if (*p < '0' || *p > '9') break;
        digits = 1;
        if (m < 100000000u) { m = m * 10 + (uint32_t)(*p - '0'); if (dot) scale--; }
        else if (!dot) scale++;
    }
    if (digits && (*p == 'e' || *p == 'E')) {
        const char *q = p + 1;
        int eneg = *q == '-', x = 0;
        if (*q == '-' || *q == '+') q++;
        if (*q >= '0' && *q <= '9') {
            for (; *q >= '0' && *q <= '9'; q++) if (x < 1000) x = x * 10 + (*q - '0');
            scale += eneg ? -x : x;
            p = q;
        }
    }
    *end = digits ? p : s;
    float f = (float)m, d = 1.0f;
    if (m == 0) scale = 0;
    for (int i = scale < 0 ? -scale : scale; i > 0; i--) d *= 10.0f;
    f = scale < 0 ? f / d : f * d;
    return neg ? -f : f;
}

static int word(const char *s, char letter, float *out)
{
    for (; *s && *s != ';' && *s != '*'; s++)
        if (toupper((unsigned char)*s) == letter) {
            const char *end; float f = number(s + 1, &end);
            if (end == s + 1) return 0;
            *out = f; return 1;
        }
    return 0;
}

static void mm(char *out, float v)
{
    long h = (long)(v * 100.0f + (v < 0 ? -0.5f : 0.5f));
    snprintf(out, 28, "%s%ld.%02ld", h < 0 ? "-" : "", labs(h) / 100, labs(h) % 100);
}

static void k3(char *out, float v)         /* K with three decimals */
{
    long t = (long)(v * 1000.0f + 0.5f);
    snprintf(out, 28, "%ld.%03ld", t / 1000, t % 1000);
}

/* Shared by G0/G1, arcs and the menu's jog. have = axes given; rel / erel = XYZ / extruder values are distances (mm).
 * flow scales what the extruder really moves. */
static int plan(const float val[AXES], unsigned have, int rel, int erel, float speed, float flow, char reply[96])
{
    int32_t pos[AXES], d[AXES] = { 0, 0, 0, 0 };
    float e_new = e_log, carry = e_carry;
    stepper_position(pos);
    float machine[3], logical[3], target[3];
    for (int k = 0; k < 3; k++) {
        machine[k] = (float)pos[k] / motion_spm[k];
        logical[k] = machine[k] - g92_off[k];
    }
    logical[2] -= bed_offset(logical[0], logical[1]);

    for (int k = 0; k < AXES; k++) {
        if (!(have & (1u << k))) continue;
        if (k == AX_E) {
            e_new = erel ? e_log + val[k] : val[k];
            float dist = (e_new - e_log) * flow;
            if (!(fabsf(dist) <= E_MAX_MOVE_MM)) { snprintf(reply, 96, "error: extruder move over %d mm", (int)E_MAX_MOVE_MM); return 0; }
            float steps = dist * motion_spm[k] + e_carry;
            d[k] = (int32_t)lroundf(steps);
            carry = steps - (float)d[k];
            continue;
        }
        target[k] = rel ? machine[k] + val[k] : val[k] + g92_off[k];
        if (home_done() & (1u << k)) {
            if (!(target[k] >= -0.01f && target[k] <= bed[k] + 0.01f)) {
                snprintf(reply, 96, "error: outside limits (0-%d)", (int)bed[k]); return 0;
            }
        } else {
            float c = (float)ref[k] / motion_spm[k];
            if (!(target[k] >= c - max_move[k] - 0.001f && target[k] <= c + max_move[k] + 0.001f)) {
                snprintf(reply, 96, "error: not homed, stay within %d mm of the start (send G28)", (int)max_move[k]);
                return 0;
            }
        }
    }
    if (!(have & 1u)) target[0] = machine[0];
    if (!(have & 2u)) target[1] = machine[1];
    float logical_z = (have & 4u) ? (rel ? logical[2] + val[2] : val[2]) : logical[2];
    target[2] = logical_z + g92_off[2] + bed_offset(target[0] - g92_off[0], target[1] - g92_off[1]);
    if (have & 7u) {
        if (home_done() & 4u) {
            if (!(target[2] >= -0.01f && target[2] <= bed[2] + 0.01f)) {
                snprintf(reply, 96, "error: outside limits (0-%d)", (int)bed[2]); return 0;
            }
        } else {
            float c = (float)ref[2] / motion_spm[2];
            if (!(target[2] >= c - max_move[2] - 0.001f && target[2] <= c + max_move[2] + 0.001f)) {
                snprintf(reply, 96, "error: not homed, stay within %d mm of the start (send G28)", (int)max_move[2]);
                return 0;
            }
        }
    }
    for (int k = 0; k < 3; k++)
        if ((have & (1u << k)) || (k == 2 && (have & 3u)))
            d[k] = (int32_t)((target[k] - machine[k]) * motion_spm[k] + (target[k] < machine[k] ? -0.5f : 0.5f));
    if (d[AX_E] && hotend_temp() < EXTRUDE_MIN_C) {
        snprintf(reply, 96, "error: cold extrusion, nozzle below %d C", EXTRUDE_MIN_C); return 0;
    }
    e_log = e_new; e_carry = carry;
    if (!d[0] && !d[1] && !d[2] && !d[3]) return 0;
    stepper_move(d, speed);
    return 1;
}

int gcode_jog(int axis, float dist, char reply[96])
{
    float v[AXES] = { 0, 0, 0, 0 };
    snprintf(reply, 96, "ok");
    if (halted) { snprintf(reply, 96, "error: halted, send M999"); return 0; }
    if (axis < 0 || axis >= AXES) return 0;
    v[axis] = dist;
    return plan(v, 1u << axis, 1, 1, axis == AX_E ? E_JOG_SPEED : 20.0f, 1.0f, reply);
}

int gcode_filament(float mm, float speed, char reply[96])
{
    float v[AXES] = { 0, 0, 0, mm };
    snprintf(reply, 96, "ok");
    if (halted) { snprintf(reply, 96, "error: halted, send M999"); return 0; }
    return plan(v, 1u << AX_E, 1, 1, speed, 1.0f, reply);
}

/* ---- G2 / G3: arcs in the XY plane, cut into straight pieces ---- */
static int arc_step(char reply[96])
{
    while (arc.i < arc.n) {
        float t = (float)++arc.i / (float)arc.n, a = arc.a0 + arc.sweep * t;
        float v[AXES] = { arc.cx + arc.r * cosf(a), arc.cy + arc.r * sinf(a),
                          arc.z0 + (arc.z1 - arc.z0) * t, arc.e0 + (arc.e1 - arc.e0) * t };
        if (plan(v, (unsigned)arc.have, 0, 0, arc.speed, flow_pct / 100.0f, reply)) return 1;
        if (reply[0] == 'e') break;
    }
    arc.n = 0;
    return 0;
}

void gcode_abort(void) { arc.n = 0; }
int gcode_arc_active(void) { return arc.n && arc.i < arc.n; }

int gcode_continue(void)
{
    char r[96];
    r[0] = 0;
    return arc.n && !halted ? arc_step(r) : 0;
}

static int arc_start(const char *args, int clockwise, char reply[96])
{
    float p[3], end[2], i = 0, j = 0, rad, v;
    unsigned have = 3u;
    gcode_position(p);
    end[0] = p[0]; end[1] = p[1];
    arc.z0 = arc.z1 = p[2]; arc.e0 = arc.e1 = e_log;
    if (word(args, 'X', &v)) end[0] = relative ? p[0] + v * unit : v * unit;
    if (word(args, 'Y', &v)) end[1] = relative ? p[1] + v * unit : v * unit;
    if (word(args, 'Z', &v)) { arc.z1 = relative ? p[2] + v * unit : v * unit; have |= 4u; }
    if (word(args, 'E', &v)) { arc.e1 = e_relative() ? e_log + v * unit : v * unit; have |= 8u; }
    if (word(args, 'R', &rad)) {                    /* radius form: find the centre */
        rad *= unit;
        float dx = end[0] - p[0], dy = end[1] - p[1], len = sqrtf(dx * dx + dy * dy);
        float h2 = rad * rad - len * len / 4.0f;
        if (!(len > 0.001f) || !(h2 >= -0.01f)) goto bad;
        float h = (h2 > 0 ? sqrtf(h2) : 0) / len * ((clockwise != (rad < 0)) ? -1.0f : 1.0f);
        i = dx / 2.0f - dy * h; j = dy / 2.0f + dx * h;
    } else {
        if (word(args, 'I', &v)) i = v * unit;
        if (word(args, 'J', &v)) j = v * unit;
    }
    arc.cx = p[0] + i; arc.cy = p[1] + j; arc.r = sqrtf(i * i + j * j);
    if (!(arc.r > 0.001f && arc.r < 2000.0f)) goto bad;
    arc.a0 = atan2f(-j, -i);
    arc.sweep = atan2f(end[1] - arc.cy, end[0] - arc.cx) - arc.a0;
    if (clockwise) { if (arc.sweep >= -0.0001f) arc.sweep -= 6.2831853f; }
    else if (arc.sweep <= 0.0001f) arc.sweep += 6.2831853f;
    arc.n = (int)ceilf(fabsf(arc.sweep) * arc.r / ARC_SEGMENT_MM);
    if (arc.n < 1) arc.n = 1;
    arc.i = 0; arc.have = (int)have; arc.speed = feed * speed_pct / 100.0f;
    return arc_step(reply) ? GC_MOVE : GC_DONE;
bad:
    snprintf(reply, 96, "error: bad arc");
    return GC_DONE;
}

/* ---- host protocol ---- */
int gcode_receive(char *line, char reply[96])
{
    char *p = line, *star = strchr(line, '*'), *semi = strchr(line, ';');
    long n = -1;
    snprintf(reply, 96, "ok");
    if (semi && (!star || semi < star)) { *semi = 0; star = 0; }
    while (*p == ' ') p++;
    if (*p == 'N' || *p == 'n') n = strtol(p + 1, &p, 10);
    while (*p == ' ') p++;
    int m110 = !strncmp(p, "M110", 4);
    if (star) {
        unsigned sum = 0;
        for (char *q = line; q < star; q++) sum ^= (unsigned char)*q;
        if (sum != (unsigned)strtoul(star + 1, 0, 10)) goto resend;
        *star = 0;
        if (n >= 0 && n != line_no + 1 && !m110) goto resend;
    }
    if (m110) { float v; line_no = word(p + 4, 'N', &v) ? (long)v : n < 0 ? 0 : n; return 0; }
    if (n >= 0) line_no = n;
    memmove(line, p, strlen(p) + 1);
    return 1;
resend:
    snprintf(reply, 96, "Error:checksum or line number\r\nResend: %ld\r\nok", line_no + 1);
    return 0;
}

int gcode_exec(const char *line, char reply[96])
{
    while (isspace((unsigned char)*line)) line++;
    if (toupper((unsigned char)*line) == 'N') { line++; while (isdigit((unsigned char)*line) || *line == ' ') line++; }
    snprintf(reply, 96, "ok");
    if (!*line || *line == ';') return 0;
    char c = (char)toupper((unsigned char)*line);
    char *end;
    long num = strtol(line + 1, &end, 10);
    if ((c != 'G' && c != 'M') || end == line + 1) goto unknown;
    const char *args = end;
    static const char letter[AXES] = { 'X', 'Y', 'Z', 'E' };
    float val;

    if (c == 'G') {
        if (num == 0 || num == 1) {
            if (halted) { snprintf(reply, 96, "error: halted, send M999"); return 0; }
            if (word(args, 'F', &val) && val > 0) feed = val * unit / 60.0f;
            float v[AXES] = { 0, 0, 0, 0 };
            unsigned have = 0;
            for (int k = 0; k < AXES; k++)
                if (word(args, letter[k], &v[k])) { have |= 1u << k; v[k] *= unit; }
            return plan(v, have, relative, e_relative(), feed * speed_pct / 100.0f, flow_pct / 100.0f, reply);
        }
        if (num == 90) { relative = 0; return 0; }
        if (num == 91) { relative = 1; return 0; }
        if (num == 2 || num == 3) {
            if (halted) { snprintf(reply, 96, "error: halted, send M999"); return 0; }
            if (word(args, 'F', &val) && val > 0) feed = val * unit / 60.0f;
            return arc_start(args, num == 2, reply);
        }
        if (num == 20) { unit = 25.4f; return 0; }
        if (num == 21) { unit = 1.0f; return 0; }
        if (num == 4) {
            float ms = word(args, 'S', &val) ? val * 1000.0f : word(args, 'P', &val) ? val : 0;
            if (!(ms > 0)) return 0;
            dwell = ms < 600000.0f ? (uint32_t)ms : 600000u;
            return GC_DWELL;
        }
        if (num == 10 || num == 11) {            /* firmware retraction: the file's E position does not change */
            int want = num == 10;
            if (want == retracted || halted) return 0;
            float v[AXES] = { 0, 0, 0, want ? -retract_mm : retract_mm }, keep = e_log;
            int r = plan(v, 8u, 1, 1, retract_speed, 1.0f, reply);
            e_log = keep;
            if (reply[0] != 'e') retracted = want;
            return r;
        }
        if (num == 92) {                         /* Marlin: G92 only renames the current position; it never changes where the head is or whether it is homed */
            int32_t pos[AXES];
            int e_set = 0;
            float want[3];
            unsigned set = 0;
            stepper_position(pos);
            for (int k = 0; k < AXES; k++)
                if (word(args, letter[k], &val)) {
                    if (!(fabsf(val) < 100000.0f)) { snprintf(reply, 96, "error: bad value"); return 0; }
                    val *= unit;
                    if (k == AX_E) { e_log = val; e_carry = 0; pos[k] = (int32_t)(val * motion_spm[k]); e_set = 1; }
                    else { want[k] = val; set |= 1u << k; }
                }
            for (int k = 0; k < 3; k++)
                if (set & (1u << k)) {
                    float x = (float)pos[0] / motion_spm[0] - g92_off[0];
                    float y = (float)pos[1] / motion_spm[1] - g92_off[1];
                    g92_off[k] = (float)pos[k] / motion_spm[k] - want[k] - (k == 2 ? bed_offset(x, y) : 0.0f);
                }
            if (e_set) stepper_set_position(pos);
            return 0;
        }
        if (num == 28) {
            if (halted) { snprintf(reply, 96, "error: halted, send M999"); return 0; }
            unsigned axes = 0;
            for (const char *p = args; *p && *p != ';' && *p != '*'; p++)
                for (int k = 0; k < 3; k++)
                    if (toupper((unsigned char)*p) == letter[k]) axes |= 1u << k;
            if (!axes || (axes & 4u)) axes = 7u;      /* Z only with X and Y parked: nozzle off the bed */
            for (int k = 0; k < 3; k++) if (axes & (1u << k)) g92_off[k] = 0;   /* homing clears any G92 shift, as in Marlin */
            home_start(axes);
            return 2;
        }
    } else {
        if (num == 17) { if (!halted) stepper_enable(1); return 0; }
        if (num == 18 || num == 84) { if (!word(args, 'S', &val)) { stepper_enable(0); gcode_forget(7); } return 0; }   /* S = idle timeout, ignored */
        if (num == 0 || num == 1 || num == 25 || num == 600) return GC_PAUSE;
        if (num == 73) {
            if (word(args, 'P', &val) && val >= 0 && val <= 100) progress = (int)val;
            if (word(args, 'R', &val) && val >= 0 && val < 1e6f) time_left = (long)val * 60;
            return 0;
        }
        if (num == 300) {                        /* Marlin: S frequency in Hz (default 260), P duration in ms (default 1000) */
            float hz = 260.0f, ms = 1000.0f;
            if (word(args, 'S', &val)) hz = val;
            if (word(args, 'P', &val)) ms = val;
            if (!(ms > 0.0f)) return 0;
            tone_ms = ms < (float)TONE_MAX_MS ? (uint32_t)ms : TONE_MAX_MS;
            tone_hz = !(hz >= (float)TONE_MIN_HZ) ? 0u : hz > (float)TONE_MAX_HZ ? TONE_MAX_HZ : (uint32_t)hz;   /* below the range (or S0) = silent: just stops any tone */
            return GC_TONE;
        }
        if (num == 117) {
            while (*args == ' ') args++;
            snprintf(message, sizeof message, "%.16s", args);
            return 0;
        }
        if (num == 92) { if (word(args, 'E', &val) && val > 1 && val < 2000) motion_spm[AX_E] = val; return 0; }
        if (num == 155) { autotemp = word(args, 'S', &val) && val > 0 && val <= 60 ? (int)val : 0; return 0; }
        if (num == 220) { if (word(args, 'S', &val) && val >= 10 && val <= 500) speed_pct = val; return 0; }
        if (num == 221) { if (word(args, 'S', &val) && val >= 10 && val <= 200) flow_pct = val; return 0; }
        if (num >= 201 && num <= 205) {
            static const float top_v[AXES] = { MAX_SPEED_XY, MAX_SPEED_XY, MAX_SPEED_Z, E_MAX_SPEED };
            static const float top_a[AXES] = { MAX_ACCEL_XY, MAX_ACCEL_XY, MAX_ACCEL_Z, E_MAX_ACCEL };
            static const float top_j[AXES] = { MAX_JERK_XY, MAX_JERK_XY, 0.4f, 5.0f };
            if (num == 204) {
                if (word(args, 'S', &val)) { limit(&motion_cfg.accel_print, val, MAX_ACCEL_XY); limit(&motion_cfg.accel_travel, val, MAX_ACCEL_XY); }
                if (word(args, 'P', &val)) limit(&motion_cfg.accel_print, val, MAX_ACCEL_XY);
                if (word(args, 'T', &val)) limit(&motion_cfg.accel_travel, val, MAX_ACCEL_XY);
                if (word(args, 'R', &val)) limit(&motion_cfg.accel_retract, val, E_MAX_ACCEL);
                return 0;
            }
            for (int k = 0; k < AXES; k++) {
                if (!word(args, letter[k], &val)) continue;
                if (num == 201) limit(&motion_cfg.amax[k], val, top_a[k]);
                if (num == 203) limit(&motion_cfg.vmax[k], val, top_v[k]);
                if (num == 205) limit(&motion_cfg.jerk[k], val, top_j[k]);
            }
            return 0;
        }
        if (num == 207) {
            if (word(args, 'S', &val) && val >= 0 && val <= 10) retract_mm = val;
            if (word(args, 'F', &val) && val > 0) retract_speed = val / 60.0f;
            return 0;
        }
        if (num == 115) { snprintf(reply, 96, "FIRMWARE_NAME:Davinci+ 1.0 EXTRUDER_COUNT:1\r\nCap:AUTOREPORT_TEMP:1\r\nCap:LIN_ADVANCE:1\r\nok"); return 0; }
        if (num == 900) {                        /* linear advance: M900 K<seconds>, K0 = off, no K = report. T, R, W, H, D (Marlin's tool and ratio words) are accepted and ignored */
            if (word(args, 'K', &val)) {
                if (!(val >= 0.0f && val <= LA_K_MAX)) { snprintf(reply, 96, "error: K out of range (0-%d)", (int)LA_K_MAX); return 0; }
                motion_set_k(val);
                return 0;
            }
            char k[28]; k3(k, motion_get_k());
            snprintf(reply, 96, "Advance K=%.12s\r\nok", k);
            return 0;
        }
        if (num == 500) return GC_SAVE;
        if (num == 501) return GC_LOAD;
        if (num == 502) {                        /* factory G-code settings (M500 afterwards to keep them) */
            motion_defaults(); motion_set_k(0.0f); motion_spm[AX_E] = E_STEPS_PER_MM;
            speed_pct = flow_pct = 100.0f; retract_mm = RETRACT_MM; retract_speed = RETRACT_SPEED;
            return 0;
        }
        if (num == 503) {
            char k[28]; k3(k, motion_get_k());
            snprintf(reply, 96, "echo:M204 P%d T%d M220 S%d M221 S%d M92 E%d M900 K%.12s\r\nok", (int)motion_cfg.accel_print,
                     (int)motion_cfg.accel_travel, (int)speed_pct, (int)flow_pct, (int)motion_spm[AX_E], k);
            return 0;
        }
        /* known and safe to ignore: wait for moves (there is no queue), bed levelling, tuning this hardware lacks */
        if (num == 400 || num == 24 || num == 108 || num == 301 || num == 420) return 0;
        if (num == 82) { emode = 1; return 0; }
        if (num == 83) { emode = 2; return 0; }
        if (num == 105) { snprintf(reply, 96, "ok T:%d /%d R:%d P:%d", hotend_temp(), hotend_target(), hotend_raw(), hotend_power()); return 0; }
        if (num == 106) { hotend_fan(!word(args, 'S', &val) || val > 0); return 0; }   /* on/off only: no speed control known */
        if (num == 107) { hotend_fan(0); return 0; }
        if (num == 112) { gcode_halt(); snprintf(reply, 96, "ok halted"); return 0; }
        if (num == 999) { halted = 0; return 0; }
        if (num == 114) {
            float p[AXES]; char x[28], y[28], z[28];
            gcode_position(p);
            mm(x, p[0]); mm(y, p[1]); mm(z, p[2]);
            char e[28];
            mm(e, e_log);
            snprintf(reply, 96, "X:%.12s Y:%.12s Z:%.12s E:%.12s\r\nok", x, y, z, e);
            return 0;
        }
        if (num == 119) {
            unsigned e = stepper_endstops();
            snprintf(reply, 96, "ok X:%u Y:%u Z:%u (raw pin levels)", e & 1, (e >> 1) & 1, (e >> 2) & 1);
            return 0;
        }
        if (num == 140 || num == 190) return 0;          /* no heated bed: accepted and ignored */
        if (num == 104 || num == 109) {
            if (!word(args, 'S', &val) && !(num == 109 && word(args, 'R', &val))) return 0;   /* no temperature given: nothing to do */
            if (!(val < 1000.0f)) { snprintf(reply, 96, "error: bad temperature"); return 0; }
            int c = (int)(val + 0.5f);
            if (c <= 0) { hotend_off(); return 0; }
            if (c > HOTEND_MAX_TARGET) { snprintf(reply, 96, "error: temperature %d C is over the limit (%d C)", c, HOTEND_MAX_TARGET); return 0; }
            if (!hotend_set_target(c, millis())) {
                snprintf(reply, 96, "error: heater refused: %s", hotend_fault() ? hotend_fault() : "no sensor reading, or below 30 C");
                return 0;
            }
            return num == 109 ? 3 : 0;                    /* M109: the caller waits until hotend_at_target() */
        }
    }
unknown:
    if (lenient) return 0;               /* slicer files: ignore what we do not know */
    snprintf(reply, 96, "echo:Unknown command: \"%.40s\"\r\nok", line);
    return 0;
}
