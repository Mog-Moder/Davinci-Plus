/* Straight-line step generator with a trapezoid speed profile. No hardware access.
 * Axes 0-2 are X, Y, Z; axis 3 (AX_E) is the extruder, which follows the XYZ path (or sets the speed on its own). */
#ifndef MOTION_H
#define MOTION_H
#include <stdint.h>
#define AXES 4
#define AX_E 3
extern float motion_spm[AXES];         /* steps per mm: X, Y, Z, E (only E is changed at run time, M92) */
/* What the slicer may set (M201/M203/M204/M205). Values are clamped to the machine maximums in config.h. */
struct motion_cfg { float vmax[AXES], amax[AXES], jerk[AXES], accel_print, accel_travel, accel_retract; };
extern struct motion_cfg motion_cfg;
void     motion_defaults(void);
#define MOTION_QUEUE 24
void     motion_queue(const int32_t delta[AXES], float feed_mm_s);  /* append; ignored when full */
void     motion_clear(void);
int      motion_room(void);
unsigned motion_dirs(void);                        /* bit k: the current move goes in the - direction */
void     motion_remaining(int32_t out[AXES]);      /* signed steps still queued */
void     motion_begin(const int32_t delta[AXES], float feed_mm_s);
uint32_t motion_next(unsigned *mask);  /* axes to step now; returns us to the next call, 0 = finished */
/* Linear advance. motion_next sets MS_ADV_FWD / MS_ADV_BACK in the mask when the extruder is to take one EXTRA step
 * in / out (not part of the file's E position, so it is not counted there). Real E step (bit 3) and advance step in
 * opposite directions in one call cancel: the caller counts the real one and moves nothing. K = 0: never set. */
#define MS_ADV_FWD  0x10u
#define MS_ADV_BACK 0x20u
void     motion_set_k(float k);   /* M900 K, seconds; only moves queued afterwards use it */
float    motion_get_k(void);
unsigned motion_flush(void);      /* queue empty: one step of taking the advance back (MS_ADV_* bit, 0 = nothing left) */
int32_t  motion_advance(void);    /* extra steps the extruder is ahead of the file right now */
void     motion_adv_reset(void);  /* the motor was released: the advance is forgotten */
#endif
