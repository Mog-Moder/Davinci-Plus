#ifndef LCD_H
#define LCD_H
#include <stdint.h>
void lcd_init(void);
void lcd_show(char rows[4][17]);
void lcd_backlight(int on);
void beep(void);
void tone(uint32_t hz, uint32_t ms);   /* M300: square wave on the buzzer, returns at once (TC3 interrupt); a new tone replaces the old, hz 0 = silence */
#endif
