/* 16x4 HD44780, 8-bit: D0-7 PC0-7, RS PC18, R/W PC8, E PA22, backlight PC10. Buzzer PA2.
 * Pins are from community notes and unconfirmed. R/W stays low: the LCD is never read. */
#include "sam4e8e.h"
#include "board.h"
#include "lcd.h"

static void us(uint32_t n)
{
    uint32_t start = DWT->CYCCNT;
    while (DWT->CYCCNT - start < n * 120u) { }
}

static void send(uint8_t v, int data)
{
    if (data) PIOC->PIO_SODR = 1u << 18; else PIOC->PIO_CODR = 1u << 18;
    PIOC->PIO_CODR = 0xFF; PIOC->PIO_SODR = v;
    us(2); PIOA->PIO_SODR = 1u << 22; us(2); PIOA->PIO_CODR = 1u << 22;
    us(60);
}

void lcd_init(void)
{
    static const uint8_t glyph[16] = { 0x04, 0x0E, 0x04, 0x15, 0x15, 0x0E, 0x04, 0x0E,   /* USB */
                                       0x0F, 0x1B, 0x1F, 0x1F, 0x11, 0x1F, 0x1F, 0x00 }; /* SD */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk; DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    PMC->PMC_PCER0 = (1u << ID_PIOA) | (1u << ID_PIOC);
    uint32_t c = 0xFFu | (1u << 8) | (1u << 10) | (1u << 18), a = (1u << 22) | (1u << 2);
    PIOC->PIO_PER = c; PIOC->PIO_CODR = c; PIOC->PIO_OER = c; PIOC->PIO_OWER = 0xFF;
    PIOA->PIO_PER = a; PIOA->PIO_CODR = a; PIOA->PIO_OER = a;
    us(50000);
    send(0x38, 0); us(5000); send(0x38, 0); us(200); send(0x38, 0);
    send(0x0C, 0); send(0x01, 0); us(3000); send(0x06, 0);
    send(0x48, 0);                               /* CGRAM slot 1 */
    for (int i = 0; i < 16; i++) send(glyph[i], 1);
    lcd_backlight(1);
}

void lcd_show(char rows[4][17])
{
    static const uint8_t addr[4] = { 0x00, 0x40, 0x10, 0x50 };
    for (int r = 0; r < 4; r++) {
        send(0x80 | addr[r], 0);
        for (int i = 0; i < 16; i++) send((uint8_t)rows[r][i], 1);
    }
}

void lcd_backlight(int on) { if (on) PIOC->PIO_SODR = 1u << 10; else PIOC->PIO_CODR = 1u << 10; }

/* M300 tone: TC1 channel 0 (= TC3) toggles PA2 on every compare match, 50 % duty. MCK/32 = 3.75 MHz, so one half period is 3.75e6 / (2 * hz) counts
 * (187 at 10 kHz, 37500 at 50 Hz). The interrupt is below the stepper timer's (TC0) priority so it can never delay a step. Duration is counted in toggles. */
static volatile uint32_t tone_left;

void TC3_Handler(void)
{
    (void)TC1->TC_CHANNEL[0].TC_SR;
    if (tone_left == 0) { TC1->TC_CHANNEL[0].TC_CCR = TC_CCR_CLKDIS; PIOA->PIO_CODR = 1u << 2; return; }
    tone_left--;
    if (PIOA->PIO_ODSR & (1u << 2)) PIOA->PIO_CODR = 1u << 2; else PIOA->PIO_SODR = 1u << 2;
}

void tone(uint32_t hz, uint32_t ms)
{
    TC1->TC_CHANNEL[0].TC_CCR = TC_CCR_CLKDIS;
    PIOA->PIO_CODR = 1u << 2;
    if (ms == 0 || hz == 0) return;             /* S0 / silence: stops any tone, no delay */
    PMC->PMC_PCER0 = 1u << ID_TC3;
    TC1->TC_CHANNEL[0].TC_CMR = TC_CMR_TCCLKS_TIMER_CLOCK3 | TC_CMR_WAVE | TC_CMR_WAVSEL_UP_RC;
    TC1->TC_CHANNEL[0].TC_RC = 3750000u / (2u * hz);
    tone_left = 2u * hz * ms / 1000u;
    TC1->TC_CHANNEL[0].TC_IER = TC_IER_CPCS;
    NVIC_SetPriority(TC3_IRQn, 3); NVIC_EnableIRQ(TC3_IRQn);
    TC1->TC_CHANNEL[0].TC_CCR = TC_CCR_CLKEN | TC_CCR_SWTRG;
}

/* faint: 4 kHz with a very short high time, 12 ms */
void beep(void)
{
    TC1->TC_CHANNEL[0].TC_CCR = TC_CCR_CLKDIS;   /* an M300 tone in progress is cut off: both drive PA2 */
    for (int i = 0; i < 48; i++) {
        PIOA->PIO_SODR = 1u << 2; us(16);
        PIOA->PIO_CODR = 1u << 2; us(234);
    }
}
