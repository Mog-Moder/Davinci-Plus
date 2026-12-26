/* Homing toward the - end; the switch is 0. "Released" is whatever the switch reads after a 5 mm back-off,
 * so pressed levels need not be known. Order X, Y, Z: the nozzle is parked off the bed before Z homes the head DOWN. */
#include "config.h"
#include "home.h"
#include "motion.h"
#include "stepper.h"

static const float search_mm[3] = { HOME_SEARCH_MM, HOME_SEARCH_MM, HOME_SEARCH_MM };
static const float fast[3] = { 20.0f, 20.0f, 2.0f }, slow[3] = { 3.0f, 3.0f, 1.0f };
static unsigned todo, done, released, hits;
static int axis, phase;
static uint32_t last_ms;
static const char *error = "";

static unsigned level(void) { return (stepper_endstops() >> axis) & 1u; }

static void move(float mm, float speed)
{
    int32_t d[4] = { 0, 0, 0, 0 };
    d[axis] = (int32_t)(mm * motion_spm[axis]);
    stepper_move(d, speed);
    hits = 0;
}

static int next_axis(void)
{
    static const int order[3] = { 0, 1, 2 };
    for (int k = 0; k < 3; k++)
        if (todo & (1u << order[k])) { axis = order[k]; phase = 0; move(5.0f, fast[axis]); return 0; }
    return 1;
}

void home_start(unsigned axes) { todo = axes; done &= ~axes; error = ""; next_axis(); }
unsigned home_done(void) { return done; }
void home_forget(unsigned axes) { done &= ~axes; }
const char *home_error(void) { return error; }

/* Give up on the axis being homed and carry on with the next one. 1 = nothing left to do. */
int home_skip(void)
{
    stepper_stop();
    todo &= ~(1u << axis);
    return next_axis();
}

static int fail(const char *why) { stepper_stop(); todo = 0; error = why; return -1; }

int home_tick(uint32_t now)
{
    if ((phase == 1 || phase == 3) && now != last_ms) {   /* 3 ms debounce */
        last_ms = now;
        hits = level() != released ? hits + 1 : 0;
        if (hits >= 3) {
            stepper_stop();
            if (phase == 1) { phase = 2; move(3.0f, fast[axis]); return 0; }
            int32_t p[4];
            stepper_position(p);
            p[axis] = 0;
            stepper_set_position(p);
            phase = 4; move(2.0f, slow[axis]); return 0;
        }
    }
    if (stepper_busy()) return 0;
    switch (phase) {
    case 0: released = level(); phase = 1; move(-search_mm[axis], fast[axis]); return 0;
    case 1: return fail("switch never triggered");
    case 2: if (level() != released) return fail("switch did not release");
            phase = 3; move(-6.0f, slow[axis]); return 0;
    case 3: return fail("switch lost on second approach");
    default:
        if (level() != released) return fail("switch stuck after homing");
        done |= 1u << axis; todo &= ~(1u << axis);
        return next_axis();
    }
}
