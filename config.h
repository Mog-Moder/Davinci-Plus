/* Build volume and hotend/extruder limits. One place to change them: soft limits, homing search distance, the
 * heater ceiling, cold-extrusion protection and the G-code limit messages follow. */
#ifndef CONFIG_H
#define CONFIG_H
#define BED_X_MM 190
#define BED_Y_MM 190
#define BED_Z_MM 190
#define Z_CAL_INSET_MM 10      /* Adv Z-offset corners are measured this far in from each bed edge; outside that the nearest corner value holds */
/* Homing searches further than the longest axis can travel. Klipper-community numbers for this board
 * are X 237, Y 217, Z 201 mm of total travel, so 190 fits, but the real travel of THIS unit is unmeasured. */
#define HOME_SEARCH_MM (BED_X_MM + 60)

/* ---- Hotend limits -------------------------------------------------------------------------------------------
 * The sensor has only been calibrated against a thermometer up to ~55 C (see hotend.c, to_c()). Above that the
 * reading is an extrapolation and cannot be trusted, so the SHIPPED limits stay inside the calibrated range:
 * nothing can be heated above HOTEND_MAX_TARGET, and the heater is cut at HOTEND_CUTOFF_C.
 *
 * To print real plastic: (1) add thermometer/raw pairs up to ~250 C to pt[] in hotend.c, (2) raise these three
 * (typical PLA: 230 / 260 / 170), (3) define HOTEND_CALIBRATED (hotend.c refuses to build otherwise).
 * EXTRUDE_MIN_C is the cold-extrusion lock: no extruder move below it. 40 C here only lets the motor be tested
 * with NO filament loaded; raise it to ~170 for real use. */
#ifndef HOTEND_MAX_TARGET
#define HOTEND_MAX_TARGET 235
#endif
#ifndef HOTEND_CUTOFF_C
#define HOTEND_CUTOFF_C   250
#endif
#ifndef EXTRUDE_MIN_C
#define EXTRUDE_MIN_C     170
#endif
#define HEAT_PRESET_C     (HOTEND_MAX_TARGET < 200 ? HOTEND_MAX_TARGET : 200)   /* Control > Heat: first value when switched on */
#define HEAT_MENU_IDLE_MS 600000u   /* a nozzle heated from the menu switches itself off after 10 min without a key press */

/* ---- Extruder (4th stepper). Pins in hw/stepper.c: step PC28, dir PD17, enable PD16. DIR polarity unverified on the printer. ----
 * E_STEPS_PER_MM is a GUESS: extrude 50 mm (M83, G1 E50 F150, hot, filament loaded), measure what went in, scale it.
 * If the filament goes the wrong way, flip E_DIR_INVERT. */
#define E_STEPS_PER_MM  96.0f
#define E_DIR_INVERT    0
#define E_MAX_SPEED     30.0f    /* mm/s of filament */
#define E_MAX_ACCEL     500.0f   /* mm/s^2 */
#define E_JOG_MM        1.0f     /* one key press in Control > Jog > Extruder */
#define E_JOG_SPEED     3.0f     /* mm/s */
#define E_MAX_MOVE_MM   200.0f   /* longest single extruder move (like Marlin's EXTRUDE_MAXLENGTH) */

/* ---- Control > Load / Unload filament. The filament path length is unmeasured: OK ends either one, the *_MAX_MM are only backstops. */
#define FIL_LOAD_SPEED      3.0f     /* mm/s, slow enough to melt what comes out */
#define FIL_LOAD_STEP_MM    5.0f
#define FIL_LOAD_MAX_MM     700.0f
#define FIL_UNLOAD_PUSH_MM  5.0f     /* pushed in first, so a fresh soft tip is pulled out */
#define FIL_UNLOAD_SPEED    10.0f    /* mm/s */
#define FIL_UNLOAD_STEP_MM  10.0f
#define FIL_UNLOAD_MAX_MM   700.0f

/* ---- Motion. MAX_* are ceilings the slicer cannot exceed; UNTESTED at these speeds, lower them if steps are lost. ---- */
#define MAX_SPEED_XY    150.0f   /* mm/s */
#define MAX_SPEED_Z     2.0f     /* 10 kHz steps, the rate already run on the printer */
#define MAX_ACCEL_XY    1000.0f  /* mm/s^2 */
#define MAX_ACCEL_Z     100.0f
#define DEFAULT_ACCEL   500.0f   /* until the slicer sends M204 */
#ifndef JERK_XY
#define JERK_XY         10.0f    /* mm/s, default for M205 X/Y */
#endif
#define MAX_JERK_XY     20.0f
#define RETRACT_MM      1.0f     /* G10/G11 defaults, changed by M207 */
#define RETRACT_SPEED   25.0f
#define ARC_SEGMENT_MM  1.0f     /* G2/G3 are cut into pieces this long */

/* ---- Linear advance (M900 K). The extruder runs ahead of the planned filament by K * (filament speed), so pressure in
 * the nozzle follows the speed changes of the print move. K is in seconds (mm of filament per mm/s of filament speed),
 * the same number as Klipper's pressure_advance. K = 0 (the default) switches it off: the step stream is then exactly the old one.
 * UNTESTED ON THE PRINTER. Start with a small K (0.02-0.1 for a short direct-drive path) and look for skipped extruder steps. */
#define LA_K_MAX        2.0f     /* largest K that M900 accepts */
#define TONE_MIN_HZ     50u      /* M300 S below this is silent (timer limit: 16-bit counter at MCK/32) */
#define TONE_MAX_HZ     10000u
#define TONE_MAX_MS     5000u    /* longest single M300 tone */
#define LA_MAX_MM       2.0f     /* the advance never pushes more than this much filament ahead */
#define LA_MIN_STEP_US  500u     /* gap between advance steps: at most 2 kHz = ~21 mm/s of filament at 96 steps/mm, on top of the normal E steps */
#define LA_FLUSH_US     500u     /* when the queue is empty the advance is taken back at this step interval */
#endif
