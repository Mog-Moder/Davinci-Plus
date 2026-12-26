/* Register handling checked against Klipper's sam4_usb.c. Test VID:PID 1209:0001. */
#include <string.h>
#include "sam4e8e.h"
#include "usb_cdc.h"

/* CSR bits where writing 1 does nothing (writing 0 would clear them) */
#define KEEP (UDP_CSR_TXCOMP | UDP_CSR_RX_DATA_BK0 | UDP_CSR_RXSETUP | \
              UDP_CSR_STALLSENT | UDP_CSR_RX_DATA_BK1)
#define BANKS (UDP_CSR_RX_DATA_BK0 | UDP_CSR_RX_DATA_BK1)

static const uint8_t dev_desc[18] = {
    18, 1, 0x00, 0x02, 2, 0, 0, 64, 0x09, 0x12, 0x01, 0x00, 0x00, 0x01, 0, 0, 0, 1 };
/* mass storage mode ("mirror SD"): one interface, two bulk endpoints */
static const uint8_t msc_dev_desc[18] = {
    18, 1, 0x00, 0x02, 0, 0, 0, 64, 0x09, 0x12, 0x02, 0x00, 0x00, 0x01, 0, 0, 0, 1 };
static const uint8_t msc_cfg_desc[32] = {
    9, 2, 32, 0, 1, 1, 0, 0x80, 250,
    9, 4, 0, 0, 2, 0x08, 0x06, 0x50, 0,  /* mass storage, SCSI, bulk-only */
    7, 5, 0x01, 2, 64, 0, 0,             /* EP1 bulk OUT */
    7, 5, 0x82, 2, 64, 0, 0 };           /* EP2 bulk IN */
static int msc_mode, msc_reset_req;
static uint32_t out_bank = UDP_CSR_RX_DATA_BK0;

static const uint8_t cfg_desc[67] = {
    9, 2, 67, 0, 2, 1, 0, 0x80, 250,
    9, 4, 0, 0, 1, 2, 2, 0, 0,          /* control interface */
    5, 0x24, 0, 0x10, 0x01,
    5, 0x24, 1, 0, 1,
    4, 0x24, 2, 2,
    5, 0x24, 6, 0, 1,
    7, 5, 0x83, 3, 8, 0, 255,           /* EP3 interrupt IN */
    9, 4, 1, 0, 2, 0x0A, 0, 0, 0,       /* data interface */
    7, 5, 0x01, 2, 64, 0, 0,            /* EP1 bulk OUT */
    7, 5, 0x82, 2, 64, 0, 0 };          /* EP2 bulk IN */

static uint8_t line_coding[7] = { 0x00, 0xC2, 0x01, 0x00, 0, 0, 8 };
static const uint8_t zeros[2];
static uint8_t cfg_value, address, want_line_coding;
static const uint8_t *in_ptr;
static unsigned in_left;
static int in_active, in_zlp, dtr, tx_busy;
static char q[1024];
static unsigned q_head, q_tail;
static uint8_t rx[256];
static unsigned rx_head, rx_tail;

static void csr_clear(int ep, uint32_t bits)
{
    UDP->UDP_CSR[ep] = (UDP->UDP_CSR[ep] | KEEP) & ~bits;
    for (int n = 1000; (UDP->UDP_CSR[ep] & bits) && n; n--) { }
}
static void csr_set(int ep, uint32_t bits)
{
    UDP->UDP_CSR[ep] = UDP->UDP_CSR[ep] | KEEP | bits;
    for (int n = 1000; (UDP->UDP_CSR[ep] & bits) != bits && n; n--) { }
}

static void ep0_send(const uint8_t *p, unsigned len, unsigned asked)
{
    in_ptr = p;
    in_left = len < asked ? len : asked;
    in_zlp = len < asked && (len % 64) == 0;   /* also covers len == 0 */
    in_active = 1;
}
static void ep0_ack(void) { ep0_send(zeros, 0, 1); }
static void ep0_stall(void) { csr_set(0, UDP_CSR_FORCESTALL); }

static void setup_packet(void)
{
    uint8_t s[8];
    for (int i = 0; i < 8; i++) s[i] = (uint8_t)UDP->UDP_FDR[0];
    if (s[0] & 0x80) csr_set(0, UDP_CSR_DIR); else csr_clear(0, UDP_CSR_DIR);
    csr_clear(0, UDP_CSR_RXSETUP);
    in_active = 0; want_line_coding = 0; address = 0;

    unsigned value = s[2] | (s[3] << 8), length = s[6] | (s[7] << 8);
    if (msc_mode && (s[0] & 0x60) == 0x20) {           /* mass storage class: Get Max LUN, Bulk-Only Reset */
        if (s[1] == 0xFE) ep0_send(zeros, 1, length);
        else if (s[1] == 0xFF) { msc_reset_req = 1; ep0_ack(); }
        else ep0_stall();
        return;
    }
    if (msc_mode && s[0] == 0x02 && s[1] == 1 && s[2] == 0) {   /* CLEAR_FEATURE(ENDPOINT_HALT) */
        int ep = s[4] & 0x0F;
        if (ep == 1 || ep == 2) {
            csr_clear(ep, UDP_CSR_FORCESTALL | UDP_CSR_STALLSENT);
            UDP->UDP_RST_EP = 1u << ep; UDP->UDP_RST_EP = 0;
            if (ep == 1) out_bank = UDP_CSR_RX_DATA_BK0; else tx_busy = 0;
        }
        ep0_ack();
        return;
    }
    if ((s[0] & 0x60) == 0x20) {                       /* CDC class */
        if (s[1] == 0x20) want_line_coding = 1;
        else if (s[1] == 0x21) ep0_send(line_coding, 7, length);
        else if (s[1] == 0x22) { dtr = value & 1; ep0_ack(); }
        else ep0_stall();
        return;
    }
    switch (s[1]) {
    case 0:  ep0_send(zeros, 2, length); break;
    case 1: case 3: case 11: ep0_ack(); break;
    case 5:  address = value & 0x7F; ep0_ack(); break;
    case 6:
        if (s[3] == 1) ep0_send(msc_mode ? msc_dev_desc : dev_desc, msc_mode ? sizeof msc_dev_desc : sizeof dev_desc, length);
        else if (s[3] == 2) ep0_send(msc_mode ? msc_cfg_desc : cfg_desc, msc_mode ? sizeof msc_cfg_desc : sizeof cfg_desc, length);
        else ep0_stall();
        break;
    case 8:  ep0_send(&cfg_value, 1, length); break;
    case 9:
        cfg_value = (uint8_t)value;
        UDP->UDP_CSR[1] = UDP_CSR_EPTYPE_BULK_OUT | UDP_CSR_EPEDS;
        UDP->UDP_CSR[2] = UDP_CSR_EPTYPE_BULK_IN | UDP_CSR_EPEDS;
        if (!msc_mode) UDP->UDP_CSR[3] = UDP_CSR_EPTYPE_INT_IN | UDP_CSR_EPEDS;
        out_bank = UDP_CSR_RX_DATA_BK0;
        UDP->UDP_GLB_STAT |= UDP_GLB_STAT_CONFG;
        tx_busy = 0;
        ep0_ack();
        break;
    default: ep0_stall();
    }
}

static void bus_reset(void)
{
    UDP->UDP_ICR = UDP_ISR_ENDBUSRES;
    UDP->UDP_RST_EP = 0x0F; UDP->UDP_RST_EP = 0;
    UDP->UDP_FADDR = UDP_FADDR_FEN;
    UDP->UDP_GLB_STAT = 0;
    UDP->UDP_CSR[0] = UDP_CSR_EPTYPE_CTRL | UDP_CSR_EPEDS;
    UDP->UDP_TXVC = UDP_TXVC_PUON;
    cfg_value = address = want_line_coding = 0;
    in_active = dtr = tx_busy = 0;
    out_bank = UDP_CSR_RX_DATA_BK0; msc_reset_req = 0;
}

void usb_init(void)
{
    PMC->PMC_PCER1 = 1u << (ID_UDP - 32);
    PMC->PMC_USB = PMC_USB_USBDIV(5 - 1);              /* 240 MHz / 5 */
    PMC->PMC_SCER = PMC_SCER_UDP;
    UDP->UDP_TXVC = UDP_TXVC_TXVDIS;                   /* detach briefly */
    for (volatile int i = 0; i < 2000000; i++) { }
    UDP->UDP_TXVC = UDP_TXVC_PUON;
}

/* Switch between the serial port (0) and a USB drive showing the SD card (1): the PC sees the printer unplugged and plugged in.
 * Two steps so the caller can keep running while the cable is "unplugged": usb_mode_begin(), wait ~400 ms, usb_mode_end(). */
void usb_mode_begin(int msc)
{
    UDP->UDP_TXVC = UDP_TXVC_TXVDIS;
    msc_mode = msc; cfg_value = 0; address = 0; in_active = dtr = tx_busy = 0; want_line_coding = 0;
    q_head = q_tail = rx_head = rx_tail = 0; out_bank = UDP_CSR_RX_DATA_BK0; msc_reset_req = 0;
}
void usb_mode_end(void) { UDP->UDP_TXVC = UDP_TXVC_PUON; }

int usb_bulk_out(uint8_t *b, unsigned max)
{
    uint32_t ready = UDP->UDP_CSR[1] & BANKS;
    if (!cfg_value || !ready) return -1;
    if (ready != BANKS) out_bank = ready;
    unsigned n = (UDP->UDP_CSR[1] & UDP_CSR_RXBYTECNT_Msk) >> UDP_CSR_RXBYTECNT_Pos, got = n;
    while (n--) { uint8_t c = (uint8_t)UDP->UDP_FDR[1]; if (max) { *b++ = c; max--; } }
    csr_clear(1, out_bank);
    out_bank ^= BANKS;
    return (int)got;
}

int usb_bulk_in(const uint8_t *p, unsigned n)
{
    if (!cfg_value || (UDP->UDP_CSR[2] & UDP_CSR_FORCESTALL)) return 0;
    if (tx_busy) {
        if (!(UDP->UDP_CSR[2] & UDP_CSR_TXCOMP)) return 0;
        csr_clear(2, UDP_CSR_TXCOMP);
        tx_busy = 0;
    }
    for (unsigned i = 0; i < n; i++) UDP->UDP_FDR[2] = p[i];
    csr_set(2, UDP_CSR_TXPKTRDY);
    tx_busy = 1;
    return 1;
}

int usb_bulk_in_ready(void)
{
    if (!cfg_value || (UDP->UDP_CSR[2] & UDP_CSR_FORCESTALL)) return 0;
    return !tx_busy || (UDP->UDP_CSR[2] & UDP_CSR_TXCOMP) != 0;
}

void usb_stall(int in) { csr_set(in ? 2 : 1, UDP_CSR_FORCESTALL); }
int  usb_stalled(int in) { return (UDP->UDP_CSR[in ? 2 : 1] & UDP_CSR_FORCESTALL) != 0; }
int  usb_msc_reset_requested(void) { int r = msc_reset_req; msc_reset_req = 0; return r; }

void usb_detach(void) { UDP->UDP_TXVC = UDP_TXVC_TXVDIS; }

void usb_poll(void)
{
    if (UDP->UDP_ISR & UDP_ISR_ENDBUSRES) { bus_reset(); return; }

    uint32_t csr = UDP->UDP_CSR[0];
    if (csr & UDP_CSR_STALLSENT) csr_clear(0, UDP_CSR_STALLSENT | UDP_CSR_FORCESTALL);
    if (csr & UDP_CSR_TXCOMP) {
        csr_clear(0, UDP_CSR_TXCOMP);
        if (address && !in_active) {                   /* status stage done */
            UDP->UDP_FADDR = UDP_FADDR_FEN | address;
            UDP->UDP_GLB_STAT |= UDP_GLB_STAT_FADDEN;
            address = 0;
        }
    }
    if (csr & UDP_CSR_RXSETUP) setup_packet();
    else if (csr & UDP_CSR_RX_DATA_BK0) {
        if (want_line_coding) {
            for (int i = 0; i < 7; i++) line_coding[i] = (uint8_t)UDP->UDP_FDR[0];
            want_line_coding = 0;
            csr_clear(0, UDP_CSR_RX_DATA_BK0);
            ep0_ack();
        } else {
            csr_clear(0, UDP_CSR_RX_DATA_BK0);
            in_active = 0;
        }
    }
    if (in_active && !(UDP->UDP_CSR[0] & (UDP_CSR_TXPKTRDY | UDP_CSR_TXCOMP))) {
        unsigned n = in_left > 64 ? 64 : in_left;
        for (unsigned i = 0; i < n; i++) UDP->UDP_FDR[0] = in_ptr[i];
        in_ptr += n; in_left -= n;
        if (!in_left) { if (n == 0 || !in_zlp) in_active = 0; }
        csr_set(0, UDP_CSR_TXPKTRDY);
    }

    if (!cfg_value || msc_mode) return;
    /* one packet at a time, only when it fits: otherwise the host is NAKed (flow control) */
    if ((UDP->UDP_CSR[1] & BANKS) && (sizeof rx - 1) - ((rx_head - rx_tail) % sizeof rx) >= 64) {
        uint32_t ready = UDP->UDP_CSR[1] & BANKS, bank = out_bank;
        if (ready != BANKS) bank = ready;
        unsigned n = (UDP->UDP_CSR[1] & UDP_CSR_RXBYTECNT_Msk) >> UDP_CSR_RXBYTECNT_Pos;
        while (n--) { rx[rx_head] = (uint8_t)UDP->UDP_FDR[1]; rx_head = (rx_head + 1) % sizeof rx; }
        csr_clear(1, bank);
        out_bank = bank ^ BANKS;
    }
    if (tx_busy && (UDP->UDP_CSR[2] & UDP_CSR_TXCOMP)) {
        csr_clear(2, UDP_CSR_TXCOMP);
        tx_busy = 0;
    }
    if (!tx_busy && dtr && q_head != q_tail) {
        for (int n = 0; n < 63 && q_tail != q_head; n++) {
            UDP->UDP_FDR[2] = (uint8_t)q[q_tail];
            q_tail = (q_tail + 1) % sizeof q;
        }
        csr_set(2, UDP_CSR_TXPKTRDY);
        tx_busy = 1;
    }
}

int usb_read(uint8_t *c)
{
    if (rx_head == rx_tail) return 0;
    *c = rx[rx_tail];
    rx_tail = (rx_tail + 1) % sizeof rx;
    return 1;
}

int usb_port_open(void) { return cfg_value && dtr; }

void usb_print(const char *s)
{
    if (!usb_port_open()) return;
    for (; *s; s++) {
        unsigned next = (q_head + 1) % sizeof q;
        if (next == q_tail) return;
        q[q_head] = *s;
        q_head = next;
    }
}
