/* Front panel, assumed active low with internal pull-ups. 20 ms debounce. */
#include "sam4e8e.h"
#include "buttons.h"

static const struct { Pio *port; uint32_t mask; const char *name; } b[BUTTON_COUNT] = {
    { PIOE, 1u << 5,  "UP" },   { PIOE, 1u << 4,  "RIGHT" }, { PIOA, 1u << 21, "DOWN" },
    { PIOB, 1u << 3,  "LEFT" }, { PIOD, 1u << 30, "HOME" },  { PIOA, 1u << 17, "OK" } };
static uint8_t stable[BUTTON_COUNT], last[BUTTON_COUNT];
static uint32_t since[BUTTON_COUNT];

void buttons_init(void)
{
    PMC->PMC_PCER0 = (1u << ID_PIOA) | (1u << ID_PIOB) | (1u << ID_PIOD) | (1u << ID_PIOE);
    for (int i = 0; i < BUTTON_COUNT; i++) {
        b[i].port->PIO_PER = b[i].mask; b[i].port->PIO_ODR = b[i].mask; b[i].port->PIO_PUER = b[i].mask;
    }
}

int buttons_poll(uint32_t now, int *pressed)
{
    for (int i = 0; i < BUTTON_COUNT; i++) {
        uint8_t v = !(b[i].port->PIO_PDSR & b[i].mask);
        if (v != last[i]) { last[i] = v; since[i] = now; }
        else if (v != stable[i] && now - since[i] >= 20) { stable[i] = v; *pressed = v; return i; }
    }
    return -1;
}

const char *button_name(int i) { return b[i].name; }
