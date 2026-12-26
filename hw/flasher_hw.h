/* Register access for flasher.c. All of it runs from RAM with interrupts off; timeouts are loop counts. */
#include "sam4e8e.h"

#define RAMFUNC __attribute__((section(".ramfunc"), noinline, long_call))
#define INL static inline __attribute__((always_inline))
#define SD_SPIN 20000000u        /* well over 0.5 s at 120 MHz, under the 1 s watchdog per wait */

INL void kick(void) { WDT->WDT_CR = WDT_CR_KEY(0xA5) | WDT_CR_WDRSTT; }
INL void hw_begin(void) { __disable_irq(); EFC->EEFC_FMR = EEFC_FMR_FWS(6); kick(); }
INL void hw_end(void) { EFC->EEFC_FMR = EEFC_FMR_FWS(5); __enable_irq(); }
INL void hw_barrier(void) { __DSB(); __ISB(); }
INL volatile uint32_t *hw_latch(uint32_t page) { return (volatile uint32_t *)(0x00400000u + page * 512u); }
INL const uint8_t *hw_flash(void) { return (const uint8_t *)0x00400000u; }
INL uint32_t hw_efc_result(void) { return EFC->EEFC_FRR; }
INL void hw_blink(uint32_t i) { if (!(i & 31u)) { if (i & 32u) PIOD->PIO_SODR = 1u << 23; else PIOD->PIO_CODR = 1u << 23; } }

/* 0 = ok, else the FSR error bits */
INL uint32_t hw_efc(uint32_t cmd, uint32_t arg)
{
    uint32_t st = 0, s;
    kick();
    EFC->EEFC_FCR = EEFC_FCR_FKEY_PASSWD | EEFC_FCR_FARG(arg) | cmd;
    do { s = EFC->EEFC_FSR; st |= s; kick(); } while (!(s & EEFC_FSR_FRDY));
    return st & (EEFC_FSR_FCMDE | EEFC_FSR_FLOCKE | EEFC_FSR_FLERR);
}

/* one block with CMD17 on the bus as sd.c left it (width and clock) */
RAMFUNC static int hw_sd_read(uint32_t addr, uint32_t *buf)
{
    uint32_t sr, bad = 0, n;
    kick();
    HSMCI->HSMCI_BLKR = HSMCI_BLKR_BCNT(1) | HSMCI_BLKR_BLKLEN(512);
    HSMCI->HSMCI_ARGR = addr;
    HSMCI->HSMCI_CMDR = 17u | (1u << 6) | (1u << 12) | (1u << 16) | (1u << 18);   /* R48, MAXLAT, start, read */
    n = SD_SPIN;
    do {
        sr = HSMCI->HSMCI_SR;
        bad |= sr & (HSMCI_SR_RINDE | HSMCI_SR_RDIRE | HSMCI_SR_RENDE | HSMCI_SR_RTOE | HSMCI_SR_RCRCE);
        if (!--n) return -1;
    } while (!(sr & HSMCI_SR_CMDRDY));
    if (bad) return -1;
    for (int i = 0; i < 128; i++) {
        n = SD_SPIN;
        while (!((sr = HSMCI->HSMCI_SR) & HSMCI_SR_RXRDY)) {
            bad |= sr & (HSMCI_SR_DCRCE | HSMCI_SR_DTOE);
            if (bad || !--n) return -1;
        }
        buf[i] = HSMCI->HSMCI_RDR;
    }
    n = SD_SPIN;
    while (!((sr = HSMCI->HSMCI_SR) & HSMCI_SR_XFRDONE)) { bad |= sr; if (!--n) return -1; }
    return (bad | sr) & (HSMCI_SR_DCRCE | HSMCI_SR_DTOE) ? -1 : 0;
}

INL void hw_reset(void)
{
    RSTC->RSTC_CR = RSTC_CR_KEY(0xA5) | RSTC_CR_PROCRST | RSTC_CR_PERRST;
    for (;;) { }
}
