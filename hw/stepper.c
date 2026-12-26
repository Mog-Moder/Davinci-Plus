/* X/Y/Z drivers. Step PC23/PC22/PC20, dir PD4/PE2/PD7, enable PD3/PD5/PD6 (high = on). TC0 ch0 times steps.
 * + is AWAY from the optical switch on every axis (X right, Y bed forward, Z head up).
 * Extruder: step PC28, dir PD17, enable PD16 (high = on). UNVERIFIED pins, see config.h. They are only turned into
 * outputs at the first extruder move.
 * + is filament INTO the nozzle (flip with E_DIR_INVERT). The extruder driver is only energised while it is used. */
#include "sam4e8e.h"
#include "config.h"
#include "motion.h"
#include "stepper.h"

static const uint32_t step_pin[4] = { 1u << 23, 1u << 22, 1u << 20, 1u << 28 };
#define ALL_STEP ((1u << 23) | (1u << 22) | (1u << 20))      /* XYZ: the extruder pin is set up on first use */
#define E_STEP   (1u << 28)
#define E_DIR    (1u << 17)   /* PD17 (PD10 is the J15 "distance" input) */
#define E_EN     (1u << 16)   /* PD16 */
#define ENABLES  ((1u << 3) | (1u << 5) | (1u << 6))

static volatile int busy;
static volatile int32_t pos[4];
static int dir[4], e_ready, drivers_on, e_on;   /* drivers_on / e_on: the drivers were already energised (back-to-back segments need no settle time) */

void stepper_init(void)
{
    PMC->PMC_PCER0 = (1u << ID_PIOC) | (1u << ID_PIOD) | (1u << ID_PIOE) | (1u << ID_TC0);
    PIOC->PIO_PER = ALL_STEP; PIOC->PIO_CODR = ALL_STEP; PIOC->PIO_OER = ALL_STEP;
    PIOD->PIO_PER = (1u << 4) | (1u << 7); PIOD->PIO_OER = (1u << 4) | (1u << 7);
    PIOE->PIO_PER = 1u << 2; PIOE->PIO_OER = 1u << 2;
    PIOD->PIO_PER = 1u << 8 | 1u << 9; PIOD->PIO_ODR = 1u << 8 | 1u << 9; PIOD->PIO_PUER = 1u << 8 | 1u << 9;
    PIOC->PIO_PER = 1u << 19; PIOC->PIO_ODR = 1u << 19; PIOC->PIO_PUER = 1u << 19;
    TC0->TC_CHANNEL[0].TC_CCR = TC_CCR_CLKDIS;
    TC0->TC_CHANNEL[0].TC_CMR = TC_CMR_TCCLKS_TIMER_CLOCK2 | TC_CMR_WAVE | TC_CMR_WAVSEL_UP_RC;
    TC0->TC_CHANNEL[0].TC_IER = TC_IER_CPCS;
    NVIC_SetPriority(TC0_IRQn, 1);
    NVIC_EnableIRQ(TC0_IRQn);
}

static void e_setup(void)
{
    if (e_ready) return;
    PIOC->PIO_PER = E_STEP; PIOC->PIO_CODR = E_STEP; PIOC->PIO_OER = E_STEP;
    PIOD->PIO_PER = E_DIR;  PIOD->PIO_OER = E_DIR;
    e_ready = 1;
}

static unsigned reversed;                     /* motors with the DIR level flipped */
void stepper_set_reverse(unsigned axes) { reversed = axes & 15u; }

static int dir_level(int k) { return (dir[k] > 0) != ((reversed >> k) & 1u); }
static int e_level(int d) { return ((d > 0) != (int)((reversed >> 3) & 1u)) != (E_DIR_INVERT != 0); }   /* DIR level for filament direction d (+1 in, -1 out) */

static unsigned released;                     /* axes held free by stepper_release */
static const uint32_t en_pin[3] = { 1u << 3, 1u << 5, 1u << 6 };

static uint32_t enable_mask(unsigned axes) { uint32_t m = 0; for (int k = 0; k < 3; k++) if (axes & (1u << k)) m |= en_pin[k]; return m; }

void stepper_enable(int on)
{
    if (on) PIOD->PIO_SODR = ENABLES & ~enable_mask(released);
    else { PIOD->PIO_CODR = ENABLES | E_EN; released = 0; drivers_on = e_on = 0; motion_adv_reset(); }
}

void stepper_release(unsigned axes) { released |= axes & 7u; PIOD->PIO_CODR = enable_mask(axes); }

void stepper_stop(void) { TC0->TC_CHANNEL[0].TC_CCR = TC_CCR_CLKDIS; busy = 0; motion_clear(); }

static void set_dirs(unsigned neg)
{
    for (int k = 0; k < 4; k++) dir[k] = (neg >> k) & 1u ? -1 : 1;
    if (dir_level(0)) PIOD->PIO_SODR = 1u << 4; else PIOD->PIO_CODR = 1u << 4;
    if (dir_level(1)) PIOE->PIO_CODR = 1u << 2; else PIOE->PIO_SODR = 1u << 2;
    if (dir_level(2)) PIOD->PIO_SODR = 1u << 7; else PIOD->PIO_CODR = 1u << 7;
    if (e_ready) { if (e_level(dir[3])) PIOD->PIO_SODR = E_DIR; else PIOD->PIO_CODR = E_DIR; }
}

/* Starts a move, or appends it to the queue while one is running (see stepper_room). */
void stepper_move(const int32_t d[4], float feed)
{
    if (!d[0] && !d[1] && !d[2] && !d[3]) return;
    __disable_irq();
    if (busy) {
        if (d[3]) { e_setup(); PIOD->PIO_SODR = E_EN; e_on = 1; }
        motion_queue(d, feed);
        __enable_irq();
        return;
    }
    __enable_irq();
    int cold = !drivers_on || (d[3] && !e_on);                     /* a driver that has to be switched on needs time to settle */
    for (int k = 0; k < 3; k++) if (d[k]) { if (released & (1u << k)) cold = 1; released &= ~(1u << k); }   /* an axis that moves is energised again */
    stepper_enable(1); drivers_on = 1;
    if (d[3]) { e_setup(); PIOD->PIO_SODR = E_EN; e_on = 1; }
    motion_begin(d, feed);
    set_dirs(motion_dirs());
    busy = 1;
    TC0->TC_CHANNEL[0].TC_RC = cold ? 15u * 2000u : 15u * 100u;   /* first step 2 ms after switching a driver on, 0.1 ms when already energised */
    TC0->TC_CHANNEL[0].TC_CCR = TC_CCR_CLKEN | TC_CCR_SWTRG;
}

int stepper_room(void) { return !busy || motion_room(); }

void TC0_Handler(void)
{
    (void)TC0->TC_CHANNEL[0].TC_SR;
    if (!busy) return;
    unsigned mask;
    uint32_t us = motion_next(&mask);
    if (!us) {                                         /* queue empty: take back the linear-advance steps, then stop */
        mask = motion_flush();
        if (!mask) { stepper_stop(); return; }
        us = LA_FLUSH_US;
    }
    set_dirs(motion_dirs());
    /* extruder: the file's own step (counted in pos) and the advance step (not counted). Opposite directions cancel: nothing moves */
    int er = ((mask >> 3) & 1u) ? dir[3] : 0;
    int ea = (mask & MS_ADV_FWD) ? 1 : (mask & MS_ADV_BACK) ? -1 : 0;
    int net = e_ready ? er + ea : 0;
    if (net && !er) { if (e_level(ea)) PIOD->PIO_SODR = E_DIR; else PIOD->PIO_CODR = E_DIR; }   /* advance step alone: its own direction */
    for (volatile int w = 0; w < 20; w++) { }          /* DIR settles before STEP */
    uint32_t sp = 0;
    for (int k = 0; k < 3; k++)
        if (mask & (1u << k)) { sp |= step_pin[k]; pos[k] += dir[k]; }
    pos[3] += er;
    if (net) sp |= E_STEP;
    PIOC->PIO_SODR = sp;
    for (volatile int w = 0; w < 60; w++) { }          /* step pulse > 1 us */
    PIOC->PIO_CODR = ALL_STEP | (e_ready ? E_STEP : 0u);
    TC0->TC_CHANNEL[0].TC_RC = us * 15u;               /* MCK/8 = 15 MHz */
}

int stepper_busy(void) { return busy; }
/* Where the machine will be when the queue is empty (the real position after stepper_stop). */
void stepper_position(int32_t p[4])
{
    __disable_irq();
    motion_remaining(p);
    for (int k = 0; k < 4; k++) p[k] += pos[k];
    __enable_irq();
}
void stepper_set_position(const int32_t p[4])          /* G92 while moving: shift, do not jump */
{
    int32_t end[4];
    __disable_irq();
    motion_remaining(end);
    for (int k = 0; k < 4; k++) pos[k] = p[k] - end[k];
    __enable_irq();
}
unsigned stepper_endstops(void)
{
    return ((PIOD->PIO_PDSR >> 8) & 1u) | (((PIOC->PIO_PDSR >> 19) & 1u) << 1) | (((PIOD->PIO_PDSR >> 9) & 1u) << 2);
}
