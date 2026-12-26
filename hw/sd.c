/* SD card over the SAM4E HSMCI, 1-bit bus, polled (no DMA). Pins PA26-PA31, peripheral C; card detect PA25.
 * Written from the datasheet and NOT yet run on the printer: if init fails the menu shows "SD err N" (N = sd_error()). */
#include "sam4e8e.h"
#include "board.h"
#include "sd.h"
#include "sdcsd.h"

#define R_NONE 0u
#define R_48   (1u << 6)
#define R_136  (2u << 6)
#define R_48B  (3u << 6)
#define SP_INIT (1u << 8)
#define MAXLAT (1u << 12)
#define TR_START (1u << 16)
#define TR_READ (1u << 18)
#define TR_MULTI (1u << 19)
#define TR_STOP (2u << 16)
#define ERR_CMD (HSMCI_SR_RINDE | HSMCI_SR_RDIRE | HSMCI_SR_RENDE | HSMCI_SR_RTOE)
#define ERR_DATA (HSMCI_SR_DCRCE | HSMCI_SR_DTOE)
#define PINS ((1u << 26) | (1u << 27) | (1u << 28) | (1u << 29) | (1u << 30) | (1u << 31))
#define CLK_SLOW 149u     /* 120 MHz / 300 = 400 kHz */
#define CLK_FAST 3u       /* 120 MHz / 8 = 15 MHz */

static uint32_t rca, resp[4], sectors;
static int sdhc, err, ready;
static int bus4 = 1;                  /* try the 4-bit bus; cleared if the check read fails so the retry uses 1 bit */
static int stream, multi;             /* open streaming transfer: 0 none, 1 read, 2 write; multi = needs CMD12 */

int sd_error(void) { return err; }
int sd_ready(void) { return ready; }
int sd_is_hc(void) { return sdhc; }
uint32_t sd_sectors(void) { return ready ? sectors : 0; }
int sd_card_present(void) { return (PIOA->PIO_PDSR & (1u << 25)) != 0; }

static int fail(int stage) { err = stage; return -1; }

/* nocrc: R2/R3 answers carry no valid CRC7 */
static int command(uint32_t idx, uint32_t flags, uint32_t arg, int nocrc)
{
    uint32_t sr, bad = 0, t = millis();
    HSMCI->HSMCI_ARGR = arg;
    HSMCI->HSMCI_CMDR = idx | flags;
    do {
        sr = HSMCI->HSMCI_SR;
        bad |= sr & (ERR_CMD | (nocrc ? 0u : HSMCI_SR_RCRCE));
        if (millis() - t > 200u) return -1;
    } while (!(sr & HSMCI_SR_CMDRDY));
    if (bad) return -1;
    resp[0] = HSMCI->HSMCI_RSPR[0];
    if ((flags & (3u << 6)) == R_136) { resp[1] = HSMCI->HSMCI_RSPR[0]; resp[2] = HSMCI->HSMCI_RSPR[0]; resp[3] = HSMCI->HSMCI_RSPR[0]; }
    if ((flags & (3u << 6)) == R_48B) {
        t = millis();
        while (!(HSMCI->HSMCI_SR & HSMCI_SR_NOTBUSY)) { wdt_kick(); if (millis() - t > 1000u) return -1; }
    }
    return 0;
}

static void pause_ms(uint32_t ms) { for (uint32_t t = millis(); millis() - t < ms; ) wdt_kick(); }

static int read_once(uint32_t lba, uint8_t *buf);

static int init_once(void)
{
    ready = 0; err = 0; rca = 0; sdhc = 0; sectors = 0;
    if (!sd_card_present()) return fail(1);
    PMC->PMC_PCER0 = 1u << ID_HSMCI;
    PIOA->PIO_PUER = PINS & ~(1u << 29);                 /* CMD and DAT lines need pull-ups, clock does not */
    PIOA->PIO_ABCDSR[0] &= ~PINS;
    PIOA->PIO_ABCDSR[1] |= PINS;                         /* peripheral C */
    PIOA->PIO_PDR = PINS;
    HSMCI->HSMCI_CR = HSMCI_CR_SWRST;
    HSMCI->HSMCI_CR = HSMCI_CR_MCIDIS | HSMCI_CR_PWSDIS;
    HSMCI->HSMCI_DTOR = HSMCI_DTOR_DTOCYC(15) | HSMCI_DTOR_DTOMUL_Msk;
    HSMCI->HSMCI_SDCR = 0;                               /* slot A, 1-bit */
    HSMCI->HSMCI_CFG = HSMCI_CFG_FIFOMODE | HSMCI_CFG_FERRCTRL;
    HSMCI->HSMCI_MR = HSMCI_MR_CLKDIV(CLK_SLOW) | HSMCI_MR_PWSDIV(7) | HSMCI_MR_RDPROOF | HSMCI_MR_WRPROOF;
    HSMCI->HSMCI_CR = HSMCI_CR_MCIEN | HSMCI_CR_PWSDIS;

    if (command(0, SP_INIT | R_NONE, 0, 0)) return fail(2);          /* 74 clocks, then idle */
    command(0, R_NONE, 0, 0);                                        /* again: a card that was in the middle of something may have missed the first */
    pause_ms(5);
    int v2 = command(8, R_48 | MAXLAT, 0x1AAu, 0) == 0 && (resp[0] & 0xFFFu) == 0x1AAu;
    uint32_t t = millis();
    for (;;) {
        wdt_kick();
        if (command(55, R_48 | MAXLAT, rca << 16, 0)) return fail(3);
        if (command(41, R_48 | MAXLAT, (v2 ? 0x40000000u : 0u) | 0x00FF8000u, 1)) return fail(18);
        if (resp[0] & 0x80000000u) break;
        if (millis() - t > 1500u) return fail(4);
    }
    sdhc = (resp[0] & 0x40000000u) != 0;
    if (command(2, R_136 | MAXLAT, 0, 1)) return fail(5);
    if (command(3, R_48 | MAXLAT, 0, 0)) return fail(6);
    rca = resp[0] >> 16;
    if (!command(9, R_136 | MAXLAT, rca << 16, 1)) {                 /* CSD (only answered before CMD7): card size, used by Format */
        uint8_t csd[16];
        for (int i = 0; i < 4; i++) { csd[4 * i] = (uint8_t)(resp[i] >> 24); csd[4 * i + 1] = (uint8_t)(resp[i] >> 16); csd[4 * i + 2] = (uint8_t)(resp[i] >> 8); csd[4 * i + 3] = (uint8_t)resp[i]; }
        sectors = csd_sectors(csd);
    }
    if (command(7, R_48B | MAXLAT, rca << 16, 0)) return fail(7);
    if (!sdhc && command(16, R_48 | MAXLAT, 512, 0)) return fail(8);
    int four = 0;
    if (bus4 && !command(55, R_48 | MAXLAT, rca << 16, 0) && !command(6, R_48 | MAXLAT, 2, 0)) {   /* ACMD6: 4-bit bus (all 4 data lines are wired) */
        HSMCI->HSMCI_SDCR = HSMCI_SDCR_SDCBUS_4;
        four = 1;
    }
    HSMCI->HSMCI_MR = (HSMCI->HSMCI_MR & ~HSMCI_MR_CLKDIV_Msk) | HSMCI_MR_CLKDIV(CLK_FAST);
    ready = 1;
    if (four) {                                          /* prove it with a real read; if it fails the retry runs on 1 bit */
        uint8_t tmp[512];
        if (read_once(0, tmp) && read_once(0, tmp)) { bus4 = 0; ready = 0; return fail(20); }
    }
    return 0;
}

/* A card that is already initialised (re-mount after Format, card swapped quickly) sometimes ignores the first
 * attempt, and only a power cycle used to fix it: so try again, with a pause, before giving up. */
int sd_init(void)
{
    for (int i = 0; i < 4; i++) {
        if (!init_once()) return 0;
        if (err == 1) break;                              /* no card: nothing to retry */
        pause_ms(150);
    }
    return -1;
}

static int start_block(uint32_t idx, uint32_t extra, uint32_t lba)
{
    HSMCI->HSMCI_BLKR = HSMCI_BLKR_BCNT(1) | HSMCI_BLKR_BLKLEN(512);
    return command(idx, R_48 | MAXLAT | TR_START | extra, sdhc ? lba : lba * 512u, 0);
}

static int read_once(uint32_t lba, uint8_t *buf)
{
    uint32_t bad = 0, t = millis();
    if (start_block(17, TR_READ, lba)) return fail(10);
    for (int i = 0; i < 128; i++) {
        uint32_t sr;
        while (!((sr = HSMCI->HSMCI_SR) & HSMCI_SR_RXRDY)) {
            bad |= sr & ERR_DATA;
            if (bad || millis() - t > 500u) return fail(11);
        }
        uint32_t w = HSMCI->HSMCI_RDR;
        buf[4 * i] = (uint8_t)w; buf[4 * i + 1] = (uint8_t)(w >> 8); buf[4 * i + 2] = (uint8_t)(w >> 16); buf[4 * i + 3] = (uint8_t)(w >> 24);
    }
    while (!(HSMCI->HSMCI_SR & HSMCI_SR_XFRDONE)) if (millis() - t > 500u) return fail(12);
    return 0;
}

int sd_read(uint32_t lba, uint8_t *buf)
{
    if (stream) sd_stream_abort();
    if (!ready || !sd_card_present()) return fail(9);
    wdt_kick();
    if (!read_once(lba, buf)) return 0;
    return read_once(lba, buf);                       /* one retry */
}

int sd_write(uint32_t lba, const uint8_t *buf)
{
    uint32_t bad = 0, t = millis();
    if (stream) sd_stream_abort();
    if (!ready || !sd_card_present()) return fail(9);
    wdt_kick();
    if (start_block(24, 0, lba)) return fail(13);
    for (int i = 0; i < 128; i++) {
        uint32_t sr;
        while (!((sr = HSMCI->HSMCI_SR) & HSMCI_SR_TXRDY)) {
            bad |= sr & ERR_DATA;
            if (bad || millis() - t > 500u) return fail(14);
        }
        HSMCI->HSMCI_TDR = (uint32_t)buf[4 * i] | ((uint32_t)buf[4 * i + 1] << 8) | ((uint32_t)buf[4 * i + 2] << 16) | ((uint32_t)buf[4 * i + 3] << 24);
    }
    t = millis();
    while (!(HSMCI->HSMCI_SR & HSMCI_SR_NOTBUSY)) { wdt_kick(); if (millis() - t > 1000u) return fail(15); }
    for (t = millis();;) {                              /* card status: ready for data and back in tran state */
        wdt_kick();
        if (command(13, R_48 | MAXLAT, rca << 16, 0)) return fail(16);
        if ((resp[0] & (1u << 8)) && ((resp[0] >> 9) & 0xF) == 4) return 0;
        if (millis() - t > 1000u) return fail(17);
    }
}

/* ---- streaming transfers (USB mass storage) ----
 * One command moves many blocks: the card does not stop between sectors, so a large read or write runs at bus speed instead of
 * paying a command + card latency per 512 bytes. Data goes through the HSMCI FIFO in small pieces (64 bytes = one USB packet);
 * RDPROOF / WRPROOF stop the SD clock by themselves while we are busy with USB, so nothing is lost. */
static int xfer_done(void)
{
    uint32_t sr = HSMCI->HSMCI_SR;
    return (sr & HSMCI_SR_XFRDONE) || ((sr & HSMCI_SR_NOTBUSY) && !(sr & HSMCI_SR_DTIP));
}

static int data_cmd(uint32_t idx, uint32_t extra, uint32_t lba, uint32_t blocks)
{
    HSMCI->HSMCI_BLKR = HSMCI_BLKR_BCNT(blocks) | HSMCI_BLKR_BLKLEN(512);
    return command(idx, R_48 | MAXLAT | TR_START | extra | (blocks > 1 ? TR_MULTI : 0u), sdhc ? lba : lba * 512u, 0);
}

static int stop_card(void) { return command(12, R_48B | MAXLAT | TR_STOP, 0, 0); }

void sd_stream_abort(void)
{
    if (!stream) return;
    int was_multi = multi, bad = 0;
    stream = multi = 0;
    if (was_multi) bad = stop_card();
    for (uint32_t t = millis(); (HSMCI->HSMCI_SR & HSMCI_SR_RXRDY) && millis() - t < 20u; ) (void)HSMCI->HSMCI_RDR;
    for (uint32_t t = millis(); !xfer_done() && millis() - t < 300u; ) wdt_kick();
    if (bad || !(HSMCI->HSMCI_SR & HSMCI_SR_NOTBUSY)) sd_init();     /* the card or the FIFO is in an unknown state: start again */
}

int sd_rd_begin(uint32_t lba, uint32_t blocks)
{
    if (stream) sd_stream_abort();
    if (!ready || !sd_card_present()) return fail(9);
    wdt_kick();
    if (data_cmd(blocks > 1 ? 18 : 17, TR_READ, lba, blocks)) return fail(10);
    stream = 1; multi = blocks > 1;
    return 0;
}

int sd_rd_data(uint8_t *buf, unsigned n)               /* n: multiple of 4 */
{
    uint32_t bad = 0, t = millis();
    for (unsigned i = 0; i < n; i += 4) {
        uint32_t sr;
        while (!((sr = HSMCI->HSMCI_SR) & HSMCI_SR_RXRDY)) {
            bad |= sr & ERR_DATA;
            if (bad || millis() - t > 500u) { sd_stream_abort(); return fail(11); }
        }
        uint32_t w = HSMCI->HSMCI_RDR;
        buf[i] = (uint8_t)w; buf[i + 1] = (uint8_t)(w >> 8); buf[i + 2] = (uint8_t)(w >> 16); buf[i + 3] = (uint8_t)(w >> 24);
    }
    return 0;
}

int sd_rd_end(void)
{
    uint32_t t = millis();
    if (stream != 1) return 0;
    while (!xfer_done()) { wdt_kick(); if (millis() - t > 500u) { sd_stream_abort(); return fail(12); } }
    stream = 0;
    if (multi) { multi = 0; if (stop_card()) return fail(19); }
    return 0;
}

int sd_wr_begin(uint32_t lba, uint32_t blocks)
{
    if (stream) sd_stream_abort();
    if (!ready || !sd_card_present()) return fail(9);
    wdt_kick();
    if (blocks > 1) {                                   /* ACMD23: tell the card how many blocks come (a speed hint; ignore failure) */
        if (!command(55, R_48 | MAXLAT, rca << 16, 0)) command(23, R_48 | MAXLAT, blocks, 0);
    }
    if (data_cmd(blocks > 1 ? 25 : 24, 0, lba, blocks)) return fail(13);
    stream = 2; multi = blocks > 1;
    return 0;
}

int sd_wr_data(const uint8_t *buf, unsigned n)         /* n: multiple of 4 */
{
    uint32_t bad = 0, t = millis();
    for (unsigned i = 0; i < n; i += 4) {
        uint32_t sr;
        while (!((sr = HSMCI->HSMCI_SR) & HSMCI_SR_TXRDY)) {
            bad |= sr & ERR_DATA;
            wdt_kick();
            if (bad || millis() - t > 1000u) { sd_stream_abort(); return fail(14); }
        }
        HSMCI->HSMCI_TDR = (uint32_t)buf[i] | ((uint32_t)buf[i + 1] << 8) | ((uint32_t)buf[i + 2] << 16) | ((uint32_t)buf[i + 3] << 24);
    }
    return 0;
}

int sd_wr_end(void)
{
    uint32_t t = millis();
    if (stream != 2) return 0;
    while (!xfer_done()) { wdt_kick(); if (millis() - t > 1000u) { sd_stream_abort(); return fail(15); } }
    stream = 0;
    if (multi) { multi = 0; if (stop_card()) return fail(19); }
    for (t = millis();;) {                              /* back in tran state and ready for data */
        wdt_kick();
        if (command(13, R_48 | MAXLAT, rca << 16, 0)) return fail(16);
        if ((resp[0] & (1u << 8)) && ((resp[0] >> 9) & 0xF) == 4) return 0;
        if (millis() - t > 1000u) return fail(17);
    }
}
