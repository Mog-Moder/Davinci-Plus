#ifndef BUTTONS_H
#define BUTTONS_H
#include <stdint.h>
#define BUTTON_COUNT 6
void buttons_init(void);
int  buttons_poll(uint32_t now, int *pressed);  /* button index on a change, else -1 */
const char *button_name(int i);
#endif
