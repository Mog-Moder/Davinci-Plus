#ifndef GCODE_H
#define GCODE_H
#include <stdint.h>
/* Run one line. reply gets the response. Returns one of GC_*. */
enum { GC_DONE, GC_MOVE,   /* a move started: when it ends call gcode_continue(), reply when that returns 0 */
       GC_HOME,            /* homing started (run home_tick) */
       GC_HEAT,            /* M109: wait until hotend_at_target() */
       GC_DWELL,           /* G4: wait gcode_dwell_ms() */
       GC_PAUSE,           /* M0 M1 M25 M600: pause a print */
       GC_SAVE,            /* M500: write the settings record to flash now (the caller refuses it while printing) */
       GC_LOAD,            /* M501: read the saved linear-advance K back */
       GC_TONE };          /* M300: caller starts a buzzer tone: gcode_tone_hz() for gcode_tone_ms() (hz 0 = silence) */
int  gcode_exec(const char *line, char reply[96]);
/* A line from USB: checks N / checksum, handles M110, strips both and any comment in place.
 * 0 = rejected or already answered (send reply), 1 = run it. */
int  gcode_receive(char *line, char reply[96]);
void gcode_abort(void);             /* a move was stopped from outside: drop the rest of an arc */
int  gcode_arc_active(void);
int  gcode_continue(void);          /* next piece of a G2/G3 arc: 1 = another move started */
void gcode_new_job(void);           /* G90 G21 M82, 100 % speed and flow, default motion limits */
uint32_t gcode_dwell_ms(void);
int  gcode_autotemp_s(void);        /* M155 interval, 0 = off */
int  gcode_progress(void);          /* M73 P, -1 = none */
long gcode_time_left(void);         /* M73 R in seconds, -1 = none */
const char *gcode_message(void);    /* M117 */
uint32_t gcode_tone_hz(void);       /* M300 S, 0 = silent (stops any tone), else TONE_MIN_HZ..TONE_MAX_HZ */
uint32_t gcode_tone_ms(void);       /* M300 P, at most TONE_MAX_MS */
int  gcode_is_halted(void);
void gcode_halt(void);              /* stop, motors off, refuse moves until M999 */
void gcode_forget(unsigned axes);   /* position no longer trusted (motors off, G92): re-centre the unhomed window */
int  gcode_jog(int axis, float mm, char reply[96]);   /* axis 0-2 X Y Z, 3 extruder. Relative move whatever G90/G91 says; 1 = move started */
int  gcode_filament(float mm, float speed, char reply[96]);   /* load / unload: relative extruder move; 1 = move started */
void gcode_set_zoffset(float mm);   /* common offset: sets all four bed corners */
void gcode_set_bed_offsets(const float mm[4]); /* bottom-left, bottom-right, top-right, top-left */
float gcode_zoffset(void);
void gcode_set_printing(int on);    /* running a slicer file: unknown codes are ignored instead of answered with an error */
void gcode_position(float mm[3]);   /* user coordinates (Z offset removed) */
float gcode_e_position(void);       /* extruder counter in mm (G92 E sets it) */
#endif
