#include "hotend.h"

/* ---- Heater output --------------------------------------------------------------------------------------------
 * The LPC takes ONE number on channel 0x10: lower = more power, 100 = off. Evidence it is "100 - duty%":
 *   - 90 for 10 s gave ~+6 C (about 10% of a ~40 W heater into a small block), 80 gives about twice that,
 *   - stock's own table sends 100 at <=115 C, 80 at 120 C and 19 at 250 C, i.e. 0% / 20% / 81% hold power.
 * Only 80, 90 and 100 have been run by THIS firmware on the printer; stock itself uses values down to 19.
 * 0 is NOT usable: it made the LPC stop answering status requests (cmdprobe). So "full power" is FULL_VAL, the
 * lowest value we send (default 5 = 95%: the same heat-up time as 100% within a few percent, without the 0 edge).
 * Once you have watched a heat-up, build with -DFULL_VAL=1 for the last 4%. Never 0. */
#ifndef FULL_VAL
#define FULL_VAL     5
#endif
#if FULL_VAL < 1 || FULL_VAL > 80
#error "FULL_VAL must be 1..80 (0 stops the LPC answering)."
#endif
#define OFF_VAL      100
#define MAX_DUTY     (100 - FULL_VAL)
#define PRO_MAX_DUTY 83

/* Heat-up: full power until the nozzle is within "lead" of the target, lead = rate of rise * LEAD_S (the nozzle keeps
 * climbing for a few seconds after power is cut: ~10 C overshoot at ~3 C/s was measured), limited to LEAD_MIN..MAX. */
#ifndef LEAD_S
#define LEAD_S       6.0f
#endif
#define LEAD_MIN_C   3.0f
#define LEAD_MAX_C   30.0f
/* Hold: feed-forward + PID (derivative on the measurement, conditional integration). Starting values; see CLAUDE.md. */
#ifndef PID_KP
#define PID_KP       4.0f      /* % power per C of error */
#endif
#ifndef PID_KI
#define PID_KI       0.10f     /* % power per C per second */
#endif
#ifndef PID_KD
#define PID_KD       18.0f     /* % power per C/s of rise */
#endif
#define INTEG_BAND_C 10.0f     /* integrate only this close to the target */
#define INTEG_MAX    60.0f
#define SLOPE_WIN_MS 4000u
#define STALE_MS     1500u
#define BOOST_MAX_MS 25000u
#define AUTO_OFF_MS  180000u /* target expires unless set again */
#define CUTOFF_C     HOTEND_CUTOFF_C
#define STALL_MS     30000u  /* HEAT: the nozzle must gain STALL_C within this time or the heater/sensor is not doing its job */
#define STALL_C      2
#define HOLD_LOSS_C  25      /* HOLD: this far below the target for HOLD_LOSS_MS = heater or sensor failed */
#define HOLD_LOSS_MS 45000u
#define RUNAWAY_C    25      /* HOLD: this far ABOVE the target while still heating = runaway */
#define SAT_MS       60000u  /* HOLD: full power this long and still > 10 C short = cannot reach the target */
#define FAN_ON_C     50

#if HOTEND_CUTOFF_C > 250
#error "The sensor table ends at 250 C: a higher cutoff would never trip."
#endif
#if HOTEND_CUTOFF_C < HOTEND_MAX_TARGET + 5
#error "HOTEND_CUTOFF_C must be at least 5 C above HOTEND_MAX_TARGET (10-15 C is better: the nozzle overshoots after a cut)."
#endif
#if EXTRUDE_MIN_C > HOTEND_MAX_TARGET
#error "EXTRUDE_MIN_C is above HOTEND_MAX_TARGET: the extruder could never run."
#endif

enum { IDLE, HEAT, HOLD };

#define HIST 32u
static int raw, target, state, fan_req, fan_on, new_sample;
static unsigned val;
static uint8_t win[32];
static int pro_model;
static unsigned slot, win_len, h_n, h_head;
static uint32_t last_status, last_tx, set_at, phase_at, now_ms, stall_at, last_ctl, loss_at, sat_at;
static uint32_t h_ms[HIST];
static int32_t h_t16[HIST];                  /* temperature history, 1/16 C */
static int stall_c;
static float integ, duty;                    /* duty: commanded power, % */
static const char *fault;

/* Sensor table of this printer's stock 2.2.0 firmware (0x456770): {12-bit value, C}. Stock uses raw * 4. */
static const int pt_jr[][2] = {
    {856,250},
    {893,245},
    {943,240},
    {1017,235},
    {1104,230},
    {1179,225},
    {1216,220},
    {1290,215},
    {1414,210},
    {1501,205},
    {1576,200},
    {1675,195},
    {1762,190},
    {1886,185},
    {1998,180},
    {2122,175},
    {2209,170},
    {2321,165},
    {2445,160},
    {2519,155},
    {2643,150},
    {2767,145},
    {2829,140},
    {2954,135},
    {3065,130},
    {3152,125},
    {3227,120},
    {3376,115},
    {3376,115},
    {3424,110},
    {3504,105},
    {3584,100},
    {3648,95},
    {3712,90},
    {3760,85},
    {3808,80},
    {3840,75},
    {3888,70},
    {3904,65},
    {3936,60},
    {3968,55},
    {3984,50},
    {4000,45},
    {4018,40},
    {4034,35},
    {4049,30},
    {4058,25},
    {4068,20},
    {4073,15},
    {4077,10},
};
static const int pt_pro[][2] = {
{872,250},{924,245},{984,240},{1044,235},{1112,230},{1184,225},{1256,220},
{1336,215},{1420,210},{1512,205},{1600,200},{1700,195},{1796,190},{1904,185},{2016,180},
{2128,175},{2240,170},{2356,165},{2472,160},{2580,155},{2688,150},{2800,145},{2912,140},
{3016,135},{3116,130},{3212,125},{3300,120},{3384,115},{3464,110},{3504,105},{3584,100},
{3648,95},{3712,90},{3760,85},{3808,80},{3840,75},{3888,70},{3904,65},{3936,60},
{3968,55},{3984,50},{4000,45},{4018,40},{4034,35},{4049,30},{4058,25},{4068,20},{4073,15},{4077,10}};
#define pt pt_jr
#define NPT_JR ((unsigned)(sizeof pt_jr / sizeof pt_jr[0]))
#define NPT_PRO ((unsigned)(sizeof pt_pro / sizeof pt_pro[0]))
static float max_duty(void) { return pro_model ? PRO_MAX_DUTY : MAX_DUTY; }
static const int (*active_pt(void))[2] { return pro_model ? pt_pro : pt_jr; }
#define NPT (pro_model ? NPT_PRO : NPT_JR)

static int to_c(int r)
{
    int v = r * 4;
    if (v <= active_pt()[0][0]) return active_pt()[0][1];                 /* clamps at 250, as stock does */
    for (unsigned i = 1; i < NPT; i++)
        if (v <= active_pt()[i][0])
            return active_pt()[i][1] + (active_pt()[i][0] - v) * (active_pt()[i-1][1] - active_pt()[i][1]) / (active_pt()[i][0] - active_pt()[i-1][0]);
    return active_pt()[NPT-1][1];
}

/* Same table, in 1/16 C (the 10-bit sensor steps are 0.3-0.6 C: whole degrees would make the PID chatter). */
static int to_c16(int r)
{
    int v = r * 4;
    if (v <= active_pt()[0][0]) return active_pt()[0][1] * 16;
    for (unsigned i = 1; i < NPT; i++)
        if (v <= active_pt()[i][0])
            return active_pt()[i][1] * 16 + (active_pt()[i][0] - v) * 16 * (active_pt()[i-1][1] - active_pt()[i][1]) / (active_pt()[i][0] - active_pt()[i-1][0]);
    return active_pt()[NPT-1][1] * 16;
}

static int fresh(void) { return raw >= 0 && now_ms - last_status <= STALE_MS; }

void hotend_set_model(int pro) { if (target) hotend_off(); pro_model = !!pro; win_len = 0; raw = -1; last_status = 0; h_n = 0; fault = 0; val = pro_model ? 1000u : OFF_VAL; slot = 0; last_tx = now_ms - 100; }

void hotend_init(uint32_t now, int watchdog_reset)
{
    raw = -1; target = 0; state = IDLE; fan_req = 0; fan_on = 1; new_sample = 0;
    val = pro_model ? 1000u : OFF_VAL; slot = 0; win_len = 0; h_n = h_head = 0; integ = duty = 0;
    last_status = 0; set_at = phase_at = 0; now_ms = now; last_tx = now - 100;
    fault = watchdog_reset ? "watchdog reset" : 0;
}

void hotend_off(void) { target = 0; state = IDLE; val = pro_model ? 1000u : OFF_VAL; duty = integ = 0; slot = 0; last_tx = now_ms - 100; }

static void trip(const char *why) { if (!fault) fault = why; hotend_off(); }

static void hist_push(uint32_t now, int t16)
{
    if (h_n && now - h_ms[(h_head - 1) & (HIST - 1)] > STALE_MS) h_n = 0;     /* gap: old samples say nothing about the slope */
    h_ms[h_head & (HIST - 1)] = now; h_t16[h_head & (HIST - 1)] = t16; h_head++;
    if (h_n < HIST) h_n++;
}

/* Rise in C/s over the last ~SLOPE_WIN_MS (0 until a second or so of samples exists). */
static float slope_cps(void)
{
    if (h_n < 4) return 0;
    unsigned nw = (h_head - 1) & (HIST - 1), old = nw;
    for (unsigned k = 1; k < h_n; k++) {
        unsigned i = (h_head - 1 - k) & (HIST - 1);
        if (h_ms[nw] - h_ms[i] > SLOPE_WIN_MS) break;
        old = i;
    }
    uint32_t span = h_ms[nw] - h_ms[old];
    if (span < 1500u) return 0;
    return (float)(h_t16[nw] - h_t16[old]) / 16.0f / ((float)span / 1000.0f);
}

/* Both send 11 EE 0C F3, but the whole frame is 18 bytes on the Jr and 28 on the Pro (captured on a Pro, so the length
 * byte is not a byte count there). Raw thermistor value: bytes 4..5 on both. */
void hotend_rx(uint8_t byte, uint32_t now)
{
    int ok = 1;
    if (win_len == 0)      ok = byte == 0x11;
    else if (win_len == 1) ok = byte == 0xEE;
    else if (win_len == 2) ok = byte == 0x0C;
    else if (win_len == 3) ok = byte == (uint8_t)~win[2];
    if (!ok) { win_len = 0; if (byte != 0x11) return; }
    win[win_len++] = byte;
    if (win_len > 4 && win_len == (pro_model ? 28u : 18u)) {
        int r = win[4] | (win[5] << 8);
        if (r <= 1023) { raw = r; last_status = now; new_sample = 1; hist_push(now, to_c16(r)); }
        win_len = 0;
    }
}

/* Power that roughly holds a given nozzle temperature (%): from stock's own table (0% up to 115 C, 20% at 120 C, 81% at 250 C),
 * straight line between. Only a starting point: the integral term trims the rest. */
static float ff_duty(int c)
{
    float d = 20.0f + 0.469f * (float)(c - 120);
    return d < 0 ? 0 : d > 85 ? 85 : d;
}

int hotend_set_target(int c, uint32_t now)
{
    now_ms = now;
    if (c == 0) { hotend_off(); return 1; }
    if (fault || c < 30 || c > HOTEND_MAX_TARGET || !fresh() || raw >= 1022) return 0;
    set_at = now;
    if (c == target) return 1;
    target = c; phase_at = now; loss_at = sat_at = 0;
    state = to_c(raw) < c - 3 ? HEAT : HOLD;
    if (state == HOLD) { integ = 0; last_ctl = now; }
    stall_c = to_c(raw); stall_at = now;
    return 1;
}

static float clampf(float x, float lo, float hi) { return x < lo ? lo : x > hi ? hi : x; }

/* One PID step per new sensor sample. */
static void pid_step(float tc, float slope)
{
    float dt = clampf((float)(now_ms - last_ctl) / 1000.0f, 0.05f, 2.0f);
    last_ctl = now_ms;
    float e = (float)target - tc, ff = ff_duty(target), pd = PID_KP * e - PID_KD * slope;
    if (e > -INTEG_BAND_C && e < INTEG_BAND_C) {                       /* conditional integration (anti-windup) */
        float ni = clampf(integ + PID_KI * e * dt, -INTEG_MAX, INTEG_MAX), u = ff + pd + ni;
        if ((u <= max_duty() || e < 0) && (u >= 0 || e > 0)) integ = ni;
    }
    duty = clampf(ff + pd + integ, 0, max_duty());
}

static void control(void)
{
    if (fresh() && to_c(raw) >= CUTOFF_C) trip("over temperature");
    if (!target) return;
    if (!fresh())            { trip("status lost"); return; }
    if (raw >= 1022)         { trip("sensor pegged or unplugged"); return; }
    if (now_ms - set_at >= AUTO_OFF_MS) { hotend_off(); return; }
    float tc = (float)to_c16(raw) / 16.0f, slope = slope_cps();
    if (state == HEAT) {
        int c = to_c(raw);
        if (now_ms - phase_at >= BOOST_MAX_MS + (target > 40 ? (uint32_t)(target - 40) * 1500u : 0u)) { trip("not heating"); return; }
        if (c >= stall_c + STALL_C) { stall_c = c; stall_at = now_ms; }
        else if (now_ms - stall_at >= STALL_MS && target > 40) { trip("not heating"); return; }
        if (tc >= (float)target - clampf(slope * LEAD_S, LEAD_MIN_C, LEAD_MAX_C)) { state = HOLD; integ = 0; last_ctl = now_ms; new_sample = 0; pid_step(tc, slope); }
        else duty = max_duty();
    } else if (state == HOLD) {
        if (new_sample) { new_sample = 0; pid_step(tc, slope); }
        /* runaway / failure checks (relative to the target; the absolute cutoff is above) */
        if (tc > (float)(target + RUNAWAY_C) && duty > 0.5f) { trip("runaway"); return; }
        if (to_c(raw) < target - HOLD_LOSS_C) { if (!loss_at) loss_at = now_ms; else if (now_ms - loss_at >= HOLD_LOSS_MS) { trip("lost temperature"); return; } }
        else loss_at = 0;
        if (duty >= max_duty() - 0.5f && tc < (float)(target - 10)) { if (!sat_at) sat_at = now_ms; else if (now_ms - sat_at >= SAT_MS) { trip("not heating"); return; } }
        else sat_at = 0;
    }
    new_sample = 0;
    int d = (int)(duty + 0.5f);
    unsigned want = pro_model ? (unsigned)(1000 - (int)(clampf((float)d, 0, PRO_MAX_DUTY) * 10.0f + 0.5f)) : (unsigned)(OFF_VAL - (int)clampf((float)d, 0, MAX_DUTY));
    if (want == (pro_model ? 1000u : OFF_VAL) && val != (pro_model ? 1000u : OFF_VAL)) { slot = 0; last_tx = now_ms - 100; }
    val = want;
}

static void send_cmd(uint8_t b0, unsigned v)
{
    if (pro_model && b0 == 0x10) {
        uint8_t hi = (uint8_t)(v >> 8), lo = (uint8_t)v, sum = (uint8_t)(b0 + hi + lo);
        uint8_t f[9] = {0x33,0xCC,0x03,0xFC,b0,hi,lo,sum,(uint8_t)~sum};
        uart1_write(f, sizeof f);
    } else {
        uint8_t sv = (uint8_t)v, sum = (uint8_t)(b0 + sv);
        uint8_t f[8] = {0x33,0xCC,0x02,0xFD,b0,sv,sum,(uint8_t)~sum};
        uart1_write(f, sizeof f);
    }
}

void hotend_poll(uint32_t now)
{
    static const uint8_t req[6] = { 0x11, 0xEE, 0x00, 0xFF, 0x00, 0xFF };
    now_ms = now;
    control();
    fan_on = fan_req || target || !fresh() || to_c(raw) >= FAN_ON_C;
    if (now - last_tx < 100) return;
    last_tx = now;
    if (slot == 0)      send_cmd(0x10, val);
    else if (slot == 1) send_cmd(0x20, (uint8_t)fan_on);
    else if (slot == 2) send_cmd(0x21, (uint8_t)fan_on);
    else if (slot == 3 && pro_model) send_cmd(0x23, (uint8_t)fan_on);   /* Pro second fan */
    else                uart1_write(req, sizeof req);
    slot = (slot + 1) % (pro_model ? 5 : 4);
}

void hotend_fan(int on)       { fan_req = !!on; }
int  hotend_temp(void)        { return fresh() ? to_c(raw) : -1; }
int  hotend_at_target(void)   { return target && fresh() && to_c(raw) >= target - 2; }
int  hotend_raw(void)         { return raw; }
int  hotend_power(void)       { return (int)(duty + 0.5f); }
int  hotend_target(void)      { return target; }
int  hotend_fan_is_on(void)   { return fan_on; }
const char *hotend_fault(void){ return fault; }
