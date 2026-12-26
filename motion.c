#include <math.h>
#include <stdlib.h>
#include "config.h"
#include "motion.h"

float motion_spm[AXES] = { 80.0f, 80.0f, 5120.0f, E_STEPS_PER_MM };
/* jerk: the largest speed step per axis (mm/s) where one segment ends and the next starts; every segment starts and ends
 * from or to a standstill. Between queued moves the speed is carried through (look-ahead). */
#define DEFAULTS { { MAX_SPEED_XY, MAX_SPEED_XY, MAX_SPEED_Z, E_MAX_SPEED }, { MAX_ACCEL_XY, MAX_ACCEL_XY, MAX_ACCEL_Z, E_MAX_ACCEL }, \
                   { JERK_XY, JERK_XY, 0.4f, 5.0f }, DEFAULT_ACCEL, DEFAULT_ACCEL, E_MAX_ACCEL }
struct motion_cfg motion_cfg = DEFAULTS;
void motion_defaults(void) { static const struct motion_cfg d = DEFAULTS; motion_cfg = d; }

struct block {
    int32_t n[AXES], major;
    unsigned neg;                      /* axes moving in the - direction */
    float u[AXES];                     /* axis mm per mm of path, signed */
    float len, mm_per_step, v, a, v0;  /* v0: safe speed from or to a standstill */
    float la;                          /* linear advance: extra E steps per mm/s of path speed (K * steps/mm * E share), 0 = none */
    float emax, entry, exit;           /* junction limit, planned entry and exit speed */
};
static struct block q[MOTION_QUEUE];
static volatile int head, count;
static int32_t err[AXES], done[AXES], i;
static float sq_now;                   /* speed squared at the last step */
static float la_k;                     /* M900 K, seconds */
static volatile int32_t adv;           /* extra extruder steps ahead of the file's E position (never negative) */
static uint32_t adv_us;                /* time since the last advance step */

void  motion_set_k(float k) { la_k = k > 0.0f ? (k > LA_K_MAX ? LA_K_MAX : k) : 0.0f; }
float motion_get_k(void) { return la_k; }
int32_t motion_advance(void) { return adv; }
void  motion_adv_reset(void) { adv = 0; }
unsigned motion_flush(void)
{
    if (adv > 0) { adv--; return MS_ADV_BACK; }
    if (adv < 0) { adv++; return MS_ADV_FWD; }
    return 0;
}

#define AT(k) q[(head + (k)) % MOTION_QUEUE]

static void load(void)
{
    i = 0;
    for (int k = 0; k < AXES; k++) { err[k] = q[head].major / 2; done[k] = 0; }
}

void motion_clear(void) { head = count = 0; adv = 0; }
int  motion_room(void) { return count < MOTION_QUEUE; }
unsigned motion_dirs(void) { return count ? q[head].neg : 0; }

void motion_remaining(int32_t out[AXES])
{
    for (int k = 0; k < AXES; k++) out[k] = 0;
    for (int b = 0; b < count; b++)
        for (int k = 0; k < AXES; k++) {
            int32_t s = AT(b).n[k] - (b ? 0 : done[k]);
            out[k] += (AT(b).neg >> k) & 1u ? -s : s;
        }
}

/* entry speeds: backwards so every move can still slow down in time, then forwards so every speed can be reached */
static void replan(void)
{
    float next = AT(count - 1).v0;
    for (int b = count - 1; b > 0; b--) {
        struct block *p = &AT(b);
        float reach = sqrtf(next * next + 2.0f * p->a * p->len);
        p->exit = next;
        next = p->entry = p->emax < reach ? p->emax : reach;
    }
    AT(0).exit = next;
    for (int b = 0; b + 1 < count; b++) {
        struct block *p = &AT(b);
        float reach = sqrtf(p->entry * p->entry + 2.0f * p->a * p->len);
        if (p->exit > reach) p->exit = AT(b + 1).entry = reach;
    }
}

void motion_queue(const int32_t delta[AXES], float feed)
{
    if (count >= MOTION_QUEUE) return;
    struct block *b = &AT(count);
    float len = 0, elen, j = 1e9f;
    b->major = 0; b->neg = 0;
    for (int k = 0; k < AXES; k++) {
        b->n[k] = labs(delta[k]);
        if (delta[k] < 0) b->neg |= 1u << k;
        if (b->n[k] > b->major) b->major = b->n[k];
    }
    if (!b->major) return;
    for (int k = 0; k < AX_E; k++) { float mm = (float)b->n[k] / motion_spm[k]; len += mm * mm; }
    len = sqrtf(len);
    elen = (float)b->n[AX_E] / motion_spm[AX_E];
    if (elen > len) len = elen;          /* the path speed is the XYZ speed, unless the extruder moves further (retract, prime, jog) */
    b->len = len;
    b->mm_per_step = len / (float)b->major;
    b->v = feed < 1.0f ? 1.0f : feed;
    int xyz = b->n[0] || b->n[1] || b->n[2];
    b->a = !b->n[AX_E] ? motion_cfg.accel_travel : xyz ? motion_cfg.accel_print : motion_cfg.accel_retract;
    for (int k = 0; k < AXES; k++) {
        float share = (float)b->n[k] / motion_spm[k] / len;   /* this axis' part of the path speed */
        b->u[k] = (b->neg >> k) & 1u ? -share : share;
        if (!b->n[k]) continue;
        if (b->v * share > motion_cfg.vmax[k]) b->v = motion_cfg.vmax[k] / share;
        if (b->a * share > motion_cfg.amax[k]) b->a = motion_cfg.amax[k] / share;
        if (j * share > motion_cfg.jerk[k]) j = motion_cfg.jerk[k] / share;
    }
    /* linear advance only on print moves: XYZ moves further than E, E goes forward */
    b->la = (la_k > 0.0f && xyz && b->n[AX_E] && !((b->neg >> AX_E) & 1u) && b->u[AX_E] < 1.0f)
            ? la_k * motion_spm[AX_E] * b->u[AX_E] : 0.0f;
    b->v0 = j > b->v ? b->v : j;
    if (b->v0 < 1.0f) b->v0 = b->v < 1.0f ? b->v : 1.0f;            /* never below the old 1 mm/s start */

    b->emax = b->entry = b->v0;
    if (count) {                                          /* junction: no axis may change speed by more than its jerk */
        struct block *p = &AT(count - 1);
        float vj = p->v < b->v ? p->v : b->v;
        for (int k = 0; k < AXES; k++) {
            float d = fabsf(b->u[k] - p->u[k]);
            if (vj * d > motion_cfg.jerk[k]) vj = motion_cfg.jerk[k] / d;
        }
        b->emax = vj < 1.0f ? 1.0f : vj;
    }
    count++;
    replan();
    if (count == 1) { load(); sq_now = b->v0 * b->v0 - 2.0f * b->a * b->mm_per_step; }
}

void motion_begin(const int32_t delta[AXES], float feed) { motion_clear(); motion_queue(delta, feed); }

uint32_t motion_next(unsigned *mask)
{
    *mask = 0;
    if (count && i >= q[head].major) {                    /* on to the next move, keeping the speed */
        float e;
        head = (head + 1) % MOTION_QUEUE; count--;
        if (!count) return 0;
        load();
        e = q[head].entry * q[head].entry;
        if (sq_now > e) sq_now = e;
    }
    if (!count) return 0;
    struct block *b = &q[head];
    for (int k = 0; k < AXES; k++) {
        err[k] += b->n[k];
        if (err[k] >= b->major) { err[k] -= b->major; *mask |= 1u << k; done[k]++; }
    }
    float step = 2.0f * b->a * b->mm_per_step;
    float sq = sq_now + step, stop = b->exit * b->exit + step * (float)(b->major - 1 - i);
    if (sq > b->v * b->v) sq = b->v * b->v;
    if (sq > stop) sq = stop;
    sq_now = sq;
    i++;
    float v = sqrtf(sq);
    uint32_t us = (uint32_t)(b->mm_per_step / v * 1e6f);
    if (b->la > 0.0f || adv) {                            /* linear advance: where should the extruder be ahead of the file at this speed? */
        float tgt = b->la * v, cap = LA_MAX_MM * motion_spm[AX_E];
        if (tgt > cap) tgt = cap;
        int32_t want = (int32_t)(tgt + 0.5f);
        unsigned real = (*mask >> AX_E) & 1u, back = (b->neg >> AX_E) & 1u;
        if (adv_us >= LA_MIN_STEP_US) {
            /* a real step in the same direction wins this call (one pulse only); in the opposite direction they cancel */
            if (want > adv && !(real && !back)) { *mask |= MS_ADV_FWD; adv++; adv_us = 0; }
            else if (want < adv && !(real && back)) { *mask |= MS_ADV_BACK; adv--; adv_us = 0; }
        }
        adv_us += us;
        if (adv_us > 1000000u) adv_us = 1000000u;
    }
    return us;
}
