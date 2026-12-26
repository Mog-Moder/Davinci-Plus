#include "sam4e8e.h"
#include "board.h"

#define PIN_LED  (1u << 23)   /* PD23 */
#define PIN_BL   (1u << 10)   /* PC10 */
#define PINS_U1  ((1u << 5) | (1u << 6))   /* PA5 RX, PA6 TX, peripheral C */
#define MCK_HZ   120000000u

static volatile uint32_t ms;
static volatile uint8_t rx[256];
static volatile uint8_t rx_head, rx_tail;
volatile uint8_t uart1_errors;           /* set on any framing/overrun error */

void SysTick_Handler(void) { ms++; }
uint32_t millis(void) { return ms; }
void wdt_kick(void) { WDT->WDT_CR = WDT_CR_KEY(0xA5) | WDT_CR_WDRSTT; }

void UART1_Handler(void)
{
    uint32_t sr = UART1->UART_SR;
    if (sr & (UART_SR_OVRE | UART_SR_FRAME)) { UART1->UART_CR = UART_CR_RSTSTA; uart1_errors |= (sr & UART_SR_FRAME) ? 2 : 1; }
    if (sr & UART_SR_RXRDY) {
        uint8_t c = (uint8_t)UART1->UART_RHR;
        uint8_t next = (uint8_t)(rx_head + 1);
        if (next != rx_tail) { rx[rx_head] = c; rx_head = next; }
    }
}

/* 120 MHz from PLLA. Uses the 12 MHz crystal (assumed, as Klipper does);
 * falls back to the internal 12 MHz RC if the crystal never starts. */
static void clock_init(void)
{
    const uint32_t key = CKGR_MOR_KEY(0x37);
    EFC->EEFC_FMR = EEFC_FMR_FWS(5);

    PMC->CKGR_MOR = key | CKGR_MOR_MOSCXTST(0xFF) | CKGR_MOR_MOSCRCEN | CKGR_MOR_MOSCXTEN
                  | (PMC->CKGR_MOR & (CKGR_MOR_MOSCSEL | CKGR_MOR_MOSCRCF_Msk));
    uint32_t n = 1000000;
    while (!(PMC->PMC_SR & PMC_SR_MOSCXTS) && --n) { }
    int have_xtal = n != 0;

    PMC->CKGR_MOR = key | CKGR_MOR_MOSCXTST(0xFF) | CKGR_MOR_MOSCRCEN | CKGR_MOR_MOSCXTEN
                  | CKGR_MOR_MOSCRCF_12_MHz | (have_xtal ? CKGR_MOR_MOSCSEL : 0);
    while (!(PMC->PMC_SR & (PMC_SR_MOSCSELS | PMC_SR_MOSCRCS))) { }

    PMC->PMC_MCKR = (PMC->PMC_MCKR & ~PMC_MCKR_CSS_Msk) | PMC_MCKR_CSS_MAIN_CLK;
    while (!(PMC->PMC_SR & PMC_SR_MCKRDY)) { }

    PMC->CKGR_PLLAR = CKGR_PLLAR_ONE | CKGR_PLLAR_MULA(19) | CKGR_PLLAR_PLLACOUNT(0x3F)
                    | CKGR_PLLAR_DIVA(1);            /* 240 MHz */
    while (!(PMC->PMC_SR & PMC_SR_LOCKA)) { }

    PMC->PMC_MCKR = PMC_MCKR_PRES_CLK_2 | PMC_MCKR_CSS_MAIN_CLK;
    while (!(PMC->PMC_SR & PMC_SR_MCKRDY)) { }
    PMC->PMC_MCKR = PMC_MCKR_PRES_CLK_2 | PMC_MCKR_CSS_PLLA_CLK;
    while (!(PMC->PMC_SR & PMC_SR_MCKRDY)) { }
}

void board_init(void)
{
    /* WDT_MR can only be written once. About 1 s (slow clock / 128). */
    WDT->WDT_MR = WDT_MR_WDV(256) | WDT_MR_WDD(0xFFF) | WDT_MR_WDRSTEN | WDT_MR_WDDBGHLT;
    wdt_kick();
    clock_init();
    wdt_kick();

    PMC->PMC_PCER0 = (1u << ID_PIOA) | (1u << ID_PIOC) | (1u << ID_PIOD);
    PMC->PMC_PCER1 = 1u << (ID_UART1 - 32);

    PIOD->PIO_PER = PIN_LED; PIOD->PIO_OER = PIN_LED;
    {   /* stepper enables PD3/5/6/16: drive LOW = drivers off (reset pull-ups leave them on) */
        uint32_t en = (1u << 3) | (1u << 5) | (1u << 6) | (1u << 16);
        PIOD->PIO_CODR = en; PIOD->PIO_PER = en; PIOD->PIO_OER = en;
    }
    PIOC->PIO_PER = PIN_BL;  PIOC->PIO_OER = PIN_BL;

    PIOA->PIO_ABCDSR[0] &= ~PINS_U1;
    PIOA->PIO_ABCDSR[1] |= PINS_U1;
    PIOA->PIO_PDR = PINS_U1;
    PIOA->PIO_PUER = 1u << 5;           /* keep RX idle if nothing drives it */

    UART1->UART_CR = UART_CR_RSTRX | UART_CR_RSTTX;
    UART1->UART_MR = UART_MR_PAR_NO;
    UART1->UART_BRGR = (MCK_HZ + 8u * 115200u) / (16u * 115200u);
    UART1->UART_IER = UART_IER_RXRDY;
    UART1->UART_CR = UART_CR_RXEN | UART_CR_TXEN;
    NVIC_EnableIRQ(UART1_IRQn);

    SysTick_Config(MCK_HZ / 1000u);
}

void lamp_set(int on)
{
    if (on) { PIOD->PIO_SODR = PIN_LED; PIOC->PIO_SODR = PIN_BL; }
    else    { PIOD->PIO_CODR = PIN_LED; PIOC->PIO_CODR = PIN_BL; }
}

void uart1_write(const uint8_t *p, unsigned int n)
{
    while (n--) {
        while (!(UART1->UART_SR & UART_SR_TXRDY)) { }
        UART1->UART_THR = *p++;
    }
}

int uart1_read(uint8_t *byte)
{
    if (rx_tail == rx_head) return 0;
    *byte = rx[rx_tail];
    rx_tail = (uint8_t)(rx_tail + 1);
    return 1;
}
