#include <string.h>
#include "msc.h"

enum { S_CBW, S_IN, S_OUT, S_CSW, S_HALT, S_WEDGED };
enum { OK = 0, FAILED = 1, PHASE = 2 };

static int st = S_CBW, media, attention, halt_in, ejected, stream, pend;
static uint32_t tag, dlen, residue, lba, sectors_left, total, moved, fetched;
static uint8_t status, sk, asc, ascq;
static uint8_t buf[64], pkt[64], inpkt[64];
static unsigned fill, pos, small, stream_in;

static void drop_stream(void) { if (stream) { sd_stream_abort(); stream = 0; } pend = 0; }

void msc_reset(void) { drop_stream(); st = S_CBW; ejected = 0; }
int  msc_busy(void) { return st != S_CBW; }
int  msc_ejected(void) { return ejected; }
void msc_media(int present)
{
    if (!present) ejected = 0;                            /* card pulled: a new card comes back as a new drive */
    present = present && !ejected;
    if (!present && media) drop_stream();
    if (present && !media) attention = 1;                 /* new card: the host must read the size again */
    media = present && sd_sectors();
}

static void sense(uint8_t k, uint8_t a, uint8_t q) { sk = k; asc = a; ascq = q; status = FAILED; }
static uint32_t be32(const uint8_t *p) { return (uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 8 | p[3]; }
static void put32(uint8_t *p, uint32_t v) { p[0] = (uint8_t)(v >> 24); p[1] = (uint8_t)(v >> 16); p[2] = (uint8_t)(v >> 8); p[3] = (uint8_t)v; }

/* a card that is not usable right now: returns 1 and sets the sense */
static int not_ready(void)
{
    if (attention) { attention = 0; sense(6, 0x28, 0); return 1; }
    if (!media) { sense(2, 0x3A, 0); return 1; }
    return 0;
}

static void answer(const uint8_t *p, unsigned n)        /* a short reply held in buf */
{
    memcpy(buf, p, n);
    fill = n; pos = 0; stream_in = 0; small = 1;
}

static void run(const uint8_t *cb, int host_in)
{
    uint8_t r[36];
    memset(r, 0, sizeof r);
    status = OK; sectors_left = 0; fill = pos = 0; small = 0; stream_in = 0;
    switch (cb[0]) {
    case 0x00: not_ready(); break;                                          /* TEST UNIT READY */
    case 0x03:                                                              /* REQUEST SENSE */
        r[0] = 0x70; r[2] = sk; r[7] = 10; r[12] = asc; r[13] = ascq;
        sk = asc = ascq = 0;
        answer(r, 18);
        break;
    case 0x12:                                                              /* INQUIRY */
        r[1] = 0x80;                                                        /* removable */
        r[2] = 4; r[3] = 2; r[4] = 31;
        memcpy(r + 8, "Davinci+", 8);
        memcpy(r + 16, "SD mirror       ", 16);
        memcpy(r + 32, "1.0 ", 4);
        answer(r, 36);
        break;
    case 0x1A: r[0] = 3; answer(r, 4); break;                               /* MODE SENSE(6): no pages, not write protected */
    case 0x5A: r[1] = 6; answer(r, 8); break;                               /* MODE SENSE(10) */
    case 0x1E: break;                                                       /* prevent/allow removal: nothing is locked, so nothing to refuse */
    case 0x1B:                                                              /* START STOP UNIT: LoEj + not Start = the PC ejected the drive */
        if (cb[4] & 2) {
            if (cb[4] & 1) ejected = 0;
            else { ejected = 1; attention = 0; }           /* from now on: no medium. The printer takes the card back. */
        }
        if (ejected) media = 0;
        break;
    case 0x35: case 0x2F: break;                                            /* synchronize cache, verify: every write is already on the card */
    case 0x25:                                                              /* READ CAPACITY(10) */
        if (not_ready()) break;
        put32(r, sd_sectors() - 1); put32(r + 4, 512);
        answer(r, 8);
        break;
    case 0x23:                                                              /* READ FORMAT CAPACITIES */
        r[3] = 8;
        put32(r + 4, media ? sd_sectors() : 0); r[8] = media ? 2 : 3; r[10] = 2;
        answer(r, 12);
        break;
    case 0x28: case 0x2A: {                                                 /* READ(10) / WRITE(10) */
        uint32_t n = (uint32_t)cb[7] << 8 | cb[8], first = be32(cb + 2);
        if (not_ready()) break;
        if (first >= sd_sectors() || n > sd_sectors() - first) { sense(5, 0x21, 0); break; }
        if (!n) break;
        if (dlen != n * 512u) { status = PHASE; break; }
        lba = first; sectors_left = n; total = n * 512u; moved = 0; fetched = 0; stream_in = cb[0] == 0x28;
        fill = pos = 0;
        break; }
    default: sense(5, 0x20, 0); break;                                      /* invalid command */
    }
    (void)host_in;
}

void msc_poll(void)
{
    if (usb_msc_reset_requested()) { drop_stream(); st = S_CBW; sk = asc = ascq = 0; }
    switch (st) {
    case S_CBW: {
        int n = usb_bulk_out(pkt, sizeof pkt);
        if (n < 0) return;
        if (n != 31 || memcmp(pkt, "USBC", 4) || (pkt[13] & 0x0F) || pkt[14] < 1 || pkt[14] > 16) {   /* not a valid CBW: stall until reset recovery */
            usb_stall(1); usb_stall(0); st = S_WEDGED; return;
        }
        tag = pkt[4] | (uint32_t)pkt[5] << 8 | (uint32_t)pkt[6] << 16 | (uint32_t)pkt[7] << 24;
        dlen = pkt[8] | (uint32_t)pkt[9] << 8 | (uint32_t)pkt[10] << 16 | (uint32_t)pkt[11] << 24;
        int host_in = pkt[12] & 0x80;
        run(pkt + 15, host_in);
        if (small) {                                                         /* reply of fixed size */
            if (!dlen) { status = PHASE; st = S_CSW; residue = 0; return; }
            total = fill < dlen ? fill : dlen; moved = 0;
            residue = dlen - total;
            if (host_in) { st = S_IN; } else { usb_stall(0); halt_in = 0; st = S_HALT; status = PHASE; }
        } else if (sectors_left && status == OK) {
            residue = 0;
            if ((host_in != 0) != (stream_in != 0)) {                      /* direction does not match the command */
                usb_stall(host_in ? 1 : 0); halt_in = host_in ? 1 : 0; status = PHASE; st = S_HALT;
            } else if (stream_in) {
                if (sd_rd_begin(lba, sectors_left)) { sense(3, 0x11, 0); residue = dlen; usb_stall(1); halt_in = 1; st = S_HALT; }
                else { stream = 1; pend = 0; st = S_IN; }
            } else {
                if (sd_wr_begin(lba, sectors_left)) { sense(3, 0x0C, 0); residue = dlen; usb_stall(0); halt_in = 0; st = S_HALT; }
                else { stream = 2; st = S_OUT; }
            }
        } else if (dlen && status != PHASE) {                               /* data expected, none given */
            residue = dlen;
            usb_stall(host_in ? 1 : 0); halt_in = host_in ? 1 : 0; st = S_HALT;
        } else { residue = status == PHASE ? dlen : 0; st = S_CSW; }
        return; }
    case S_IN: {
        if (moved >= total) { st = S_CSW; return; }
        if (small) {                                                         /* short reply held in buf */
            unsigned c = fill - pos > 64 ? 64 : fill - pos;
            if (c > total - moved) c = total - moved;
            if (!usb_bulk_in(buf + pos, c)) return;
            pos += c; moved += c;
            if (moved >= total) { residue = dlen - moved; st = S_CSW; }
            return;
        }
        if (!pend) {                                                         /* fetch the next 64 bytes while the previous packet is on the wire */
            unsigned c = total - fetched > 64 ? 64 : (unsigned)(total - fetched);
            if (sd_rd_data(inpkt, c)) { stream = 0; sense(3, 0x11, 0); residue = dlen - moved; usb_stall(1); halt_in = 1; st = S_HALT; return; }
            pend = (int)c; fetched += c;
        }
        if (!usb_bulk_in(inpkt, (unsigned)pend)) return;
        moved += (uint32_t)pend; pend = 0;
        if (moved >= total) {
            residue = 0;
            if (sd_rd_end()) { stream = 0; sense(3, 0x11, 0); }
            stream = 0; st = S_CSW;
        }
        return; }
    case S_OUT: {
        int n = usb_bulk_out(pkt, sizeof pkt);
        if (n < 0) return;
        if ((unsigned)n > total - moved) n = (int)(total - moved);
        if ((n & 3) || sd_wr_data(pkt, (unsigned)n)) { stream = 0; sense(3, 0x0C, 0); residue = dlen - moved; usb_stall(0); halt_in = 0; st = S_HALT; sd_stream_abort(); return; }
        moved += (uint32_t)n;
        if (moved >= total) {
            residue = 0;
            if (sd_wr_end()) sense(3, 0x0C, 0);
            stream = 0; st = S_CSW;
        }
        return; }
    case S_HALT:
        if (usb_stalled(halt_in)) return;                                    /* wait until the host clears the halt */
        st = S_CSW;
        return;
    case S_CSW: {
        uint8_t csw[13] = { 'U', 'S', 'B', 'S' };
        csw[4] = (uint8_t)tag; csw[5] = (uint8_t)(tag >> 8); csw[6] = (uint8_t)(tag >> 16); csw[7] = (uint8_t)(tag >> 24);
        csw[8] = (uint8_t)residue; csw[9] = (uint8_t)(residue >> 8); csw[10] = (uint8_t)(residue >> 16); csw[11] = (uint8_t)(residue >> 24);
        csw[12] = status;
        if (usb_bulk_in(csw, sizeof csw)) st = S_CBW;
        return; }
    default: return;
    }
}
