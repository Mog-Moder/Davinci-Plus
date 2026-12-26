#ifndef STEPPER_H
#define STEPPER_H
#include <stdint.h>
void stepper_init(void);
void stepper_move(const int32_t delta[4], float feed_mm_s);   /* X Y Z E steps */
int  stepper_busy(void);
void stepper_stop(void);             /* immediate, position stays counted */
void stepper_enable(int on);
void stepper_set_reverse(unsigned axes);   /* flip the DIR level (bit0 X .. bit3 E); only while stopped. Counted positions keep their sign */
void stepper_release(unsigned axes); /* de-energise these axes (bit0 X, bit1 Y, bit2 Z) and keep them free until they are asked to move */
void stepper_position(int32_t pos[4]);
void stepper_set_position(const int32_t pos[4]);
unsigned stepper_endstops(void);     /* raw levels: bit0 X(PD8) bit1 Y(PC19) bit2 Z(PD9) */
int stepper_room(void);
#endif
