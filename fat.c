#include <string.h>
#include "fat.h"

static const struct fat_io *io;
static uint32_t part_lba, fat_lba, root_lba, data_lba, root_cluster, clusters;
static uint32_t spc, nfats, fat_size, fsinfo_lba;
static int fat32, mounted;
static uint8_t dir[512], fatb[512];
static uint32_t dir_at = 0xFFFFFFFFu, fat_at = 0xFFFFFFFFu;

static uint16_t u16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static uint32_t u32(const uint8_t *p) { return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24); }

static int load(uint8_t *buf, uint32_t *at, uint32_t lba)
{
    if (*at == lba) return 0;
    *at = 0xFFFFFFFFu;
    if (io->read(lba, buf)) return -1;
    *at = lba;
    return 0;
}

int fat_mount(const struct fat_io *card)
{
    uint8_t s[512];
    io = card; mounted = 0; dir_at = fat_at = 0xFFFFFFFFu; part_lba = 0;
    if (io->read(0, s)) return -1;
    if (s[510] != 0x55 || s[511] != 0xAA) return -2;
    /* a boot sector says 512 bytes/sector and a power-of-two cluster size; an MBR does not */
    if (!(u16(s + 11) == 512 && s[13] && !(s[13] & (s[13] - 1)))) {
        uint32_t start = 0;
        for (int i = 0; i < 4; i++) {
            const uint8_t *e = s + 446 + 16 * i;
            if (e[4] == 0x04 || e[4] == 0x06 || e[4] == 0x0B || e[4] == 0x0C || e[4] == 0x0E) { start = u32(e + 8); break; }
        }
        if (!start || io->read(start, s)) return -3;
        if (s[510] != 0x55 || s[511] != 0xAA) return -2;
        part_lba = start;
    }
    if (u16(s + 11) != 512 || !s[13] || (s[13] & (s[13] - 1))) return -4;
    spc = s[13]; nfats = s[16];
    uint32_t reserved = u16(s + 14), root_entries = u16(s + 17);
    uint32_t total = u16(s + 19) ? u16(s + 19) : u32(s + 32);
    fat_size = u16(s + 22) ? u16(s + 22) : u32(s + 36);
    if (!nfats || !fat_size || !total) return -4;
    uint32_t root_sectors = (root_entries * 32 + 511) / 512;
    fat_lba = part_lba + reserved;
    root_lba = fat_lba + nfats * fat_size;
    data_lba = root_lba + root_sectors;
    clusters = (total - reserved - nfats * fat_size - root_sectors) / spc;
    fat32 = u16(s + 22) == 0;                     /* FAT32 has no 16-bit FAT size; some tools make small FAT32 volumes */
    if (!fat32 && clusters < 4085) return -5;     /* FAT12 */
    root_cluster = fat32 ? u32(s + 44) : 0;
    fsinfo_lba = fat32 && u16(s + 48) && u16(s + 48) < reserved ? part_lba + u16(s + 48) : 0;
    mounted = 1;
    return 0;
}

static uint32_t eoc(void) { return fat32 ? 0x0FFFFFF8u : 0xFFF8u; }

static uint32_t fat_get(uint32_t c)               /* next cluster, or >= eoc() at the end / on error */
{
    uint32_t off = c * (fat32 ? 4u : 2u);
    if (c < 2 || c >= clusters + 2 || load(fatb, &fat_at, fat_lba + off / 512)) return 0xFFFFFFFFu;
    const uint8_t *p = fatb + off % 512;
    return fat32 ? (u32(p) & 0x0FFFFFFFu) : u16(p);
}

static int fat_set(uint32_t c, uint32_t v)
{
    uint32_t off = c * (fat32 ? 4u : 2u);
    if (c < 2 || c >= clusters + 2) return -1;
    for (uint32_t f = 0; f < nfats; f++) {
        uint32_t lba = fat_lba + f * fat_size + off / 512;
        uint32_t at = 0xFFFFFFFFu;
        uint8_t tmp[512];
        if (load(tmp, &at, lba)) return -1;
        uint8_t *p = tmp + off % 512;
        if (fat32) { uint32_t o = u32(p); v = (o & 0xF0000000u) | (v & 0x0FFFFFFFu); p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24); }
        else { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
        if (!io->write || io->write(lba, tmp)) return -1;
    }
    fat_at = 0xFFFFFFFFu;
    return 0;
}

static uint32_t clus_lba(uint32_t c) { return data_lba + (c - 2) * spc; }

/* sector holding directory entry number n of the root directory, 0 = past the end */
static uint32_t dir_sector(uint32_t n)
{
    uint32_t sec = n / 16;
    if (!fat32) return sec < (data_lba - root_lba) ? root_lba + sec : 0;
    uint32_t c = root_cluster;
    for (uint32_t i = sec / spc; i; i--) { c = fat_get(c); if (c < 2 || c >= eoc()) return 0; }
    return clus_lba(c) + sec % spc;
}

static int ext_is_gcode(const char *name)
{
    const char *dot = 0;
    for (const char *p = name; *p; p++) if (*p == '.') dot = p;
    if (!dot) return 0;
    char e[8]; unsigned n = 0;
    for (dot++; *dot && n < 7; dot++, n++) e[n] = (char)(*dot >= 'A' && *dot <= 'Z' ? *dot + 32 : *dot);
    e[n] = 0;
    return !strcmp(e, "gcode") || !strcmp(e, "gco") || !strcmp(e, "gc") || !strcmp(e, "g");
}

static uint8_t sfn_sum(const uint8_t *e) { uint8_t s = 0; for (int i = 0; i < 11; i++) s = (uint8_t)(((s & 1) << 7) + (s >> 1) + e[i]); return s; }

static int lower_cmp(const char *a, const char *b)
{
    for (;; a++, b++) {
        char x = *a, y = *b;
        if (x >= 'A' && x <= 'Z') x = (char)(x + 32);
        if (y >= 'A' && y <= 'Z') y = (char)(y + 32);
        if (x != y) return x < y ? -1 : 1;
        if (!x) return 0;
    }
}

/* want = 0: all .gcode files, sorted. Otherwise only the file of that name, whatever its extension. */
static int scan(struct fat_entry *out, int max, const char *want)
{
    if (!mounted) return -1;
    int n = 0;
    char lfn[256]; int have_lfn = 0, lfn_first = 0; uint8_t lfn_sum = 0;
    for (uint32_t i = 0;; i++) {
        uint32_t lba = dir_sector(i);
        if (!lba || load(dir, &dir_at, lba)) break;
        const uint8_t *e = dir + (i % 16) * 32;
        if (e[0] == 0) break;
        if (e[0] == 0xE5) { have_lfn = 0; continue; }
        if (e[11] == 0x0F) {
            unsigned seq = e[0] & 0x1F;
            if (e[0] & 0x40) { memset(lfn, 0, sizeof lfn); have_lfn = 1; lfn_first = (int)i; lfn_sum = e[13]; }
            if (!have_lfn || seq < 1 || seq > 19 || e[13] != lfn_sum) { have_lfn = 0; continue; }
            static const uint8_t pos[13] = { 1, 3, 5, 7, 9, 14, 16, 18, 20, 22, 24, 28, 30 };
            for (int k = 0; k < 13; k++) {
                unsigned at = (seq - 1) * 13 + (unsigned)k;
                uint16_t ch = u16(e + pos[k]);
                if (at < 255 && ch != 0 && ch != 0xFFFF) lfn[at] = ch < 128 ? (char)ch : '?';
            }
            continue;
        }
        int ok = !(e[11] & 0x1A) && e[0] != '.';           /* not volume label, directory or hidden */
        char name[256];
        if (have_lfn && lfn_sum == sfn_sum(e) && lfn[0]) { strncpy(name, lfn, 255); name[255] = 0; }
        else {
            unsigned k = 0;
            for (int j = 0; j < 8 && e[j] != ' '; j++) { char ch = (char)e[j]; if (ch == 5) ch = (char)0xE5; name[k++] = (e[12] & 0x08) && ch >= 'A' && ch <= 'Z' ? (char)(ch + 32) : ch; }
            if (e[8] != ' ') {
                name[k++] = '.';
                for (int j = 8; j < 11 && e[j] != ' '; j++) { char ch = (char)e[j]; name[k++] = (e[12] & 0x10) && ch >= 'A' && ch <= 'Z' ? (char)(ch + 32) : ch; }
            }
            name[k] = 0;
        }
        int first = have_lfn ? lfn_first : (int)i;
        have_lfn = 0;
        if (!ok || name[0] == '.' || (want ? lower_cmp(name, want) != 0 : !ext_is_gcode(name)) || n >= max || n >= FAT_MAX_FILES) continue;
        struct fat_entry *o = &out[n++];
        strncpy(o->name, name, FAT_NAME_MAX - 1); o->name[FAT_NAME_MAX - 1] = 0;
        o->size = u32(e + 28);
        o->cluster = ((uint32_t)u16(e + 20) << 16 | u16(e + 26)) & (fat32 ? 0x0FFFFFFFu : 0xFFFFu);
        o->first = (uint16_t)first; o->last = (uint16_t)i;
    }
    for (int a = 1; a < n; a++) {                  /* insertion sort by name */
        struct fat_entry t = out[a]; int b = a - 1;
        while (b >= 0 && lower_cmp(out[b].name, t.name) > 0) { out[b + 1] = out[b]; b--; }
        out[b + 1] = t;
    }
    return n;
}

int fat_scan(struct fat_entry *out, int max) { return scan(out, max, 0); }

int fat_find(const char *name, struct fat_entry *out) { return scan(out, 1, name) == 1 ? 0 : -1; }

int fat_sectors(const struct fat_entry *e, uint32_t *lba, int max)
{
    if (!mounted) return -1;
    int need = (int)((e->size + 511u) / 512u), n = 0;
    if (e->size > (uint32_t)max * 512u) return -1;
    for (uint32_t c = e->cluster; n < need; c = fat_get(c)) {
        if (c < 2 || c >= clusters + 2) return -1;           /* chain ends before the file does */
        for (uint32_t s = 0; s < spc && n < need; s++) lba[n++] = clus_lba(c) + s;
    }
    return n;
}

void fat_open(struct fat_file *f, const struct fat_entry *e)
{
    f->left = e->size; f->cluster = e->cluster; f->sec_in_cl = 0; f->off = 512; f->have = 0;
}

int fat_read(struct fat_file *f, uint8_t *buf, unsigned n)
{
    unsigned got = 0;
    while (got < n && f->left) {
        if (f->off >= 512) {
            if (f->cluster < 2 || f->cluster >= eoc()) return -1;
            if (io->read(clus_lba(f->cluster) + f->sec_in_cl, f->buf)) return -1;
            f->off = 0;
            if (++f->sec_in_cl == spc) { f->sec_in_cl = 0; f->cluster = fat_get(f->cluster); }
        }
        unsigned take = 512u - f->off;
        if (take > n - got) take = n - got;
        if (take > f->left) take = f->left;
        memcpy(buf + got, f->buf + f->off, take);
        f->off = (uint16_t)(f->off + take); f->left -= take; got += take;
    }
    return (int)got;
}

int fat_delete(const struct fat_entry *e)
{
    if (!mounted || !io->write) return -1;
    /* directory entries first: a power cut then leaves lost clusters (harmless), not a file that points at free space */
    for (uint32_t i = e->first; i <= e->last; i++) {
        uint32_t lba = dir_sector(i);
        if (!lba || load(dir, &dir_at, lba)) return -1;
        dir[(i % 16) * 32] = 0xE5;
        if (io->write(lba, dir)) { dir_at = 0xFFFFFFFFu; return -1; }
    }
    uint32_t c = e->cluster, freed = 0;
    for (uint32_t guard = 0; c >= 2 && c < eoc() && guard < clusters; guard++) {
        uint32_t next = fat_get(c);
        if (fat_set(c, 0)) return -1;
        freed++;
        c = next;
    }
    if (fsinfo_lba && freed) {                       /* keep the FAT32 free-cluster hint right so a PC does not nag */
        uint8_t fi[512];
        if (!io->read(fsinfo_lba, fi) && u32(fi) == 0x41615252u && u32(fi + 484) == 0x61417272u && u32(fi + 488) != 0xFFFFFFFFu) {
            uint32_t n = u32(fi + 488) + freed;
            fi[488] = (uint8_t)n; fi[489] = (uint8_t)(n >> 8); fi[490] = (uint8_t)(n >> 16); fi[491] = (uint8_t)(n >> 24);
            if (io->write(fsinfo_lba, fi)) return -1;
        }
    }
    return 0;
}

/* ---- format ---- */
static uint32_t f_done, f_total;
static int f_pct, (*f_tick)(int);

static void p16(uint8_t *p, uint32_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static void p32(uint8_t *p, uint32_t v) { p16(p, v); p16(p + 2, v >> 16); }

static int fw(uint32_t lba, const uint8_t *buf)
{
    if (io->write(lba, buf)) return -3;
    f_done++;
    int pct = (int)((uint64_t)f_done * 100u / f_total);
    if (pct != f_pct) { f_pct = pct; if (f_tick && f_tick(pct)) return -4; }
    return 0;
}

static uint32_t fat32_sectors(uint32_t total, uint32_t reserved, uint32_t per_cluster)   /* the size formula from Microsoft's FAT spec */
{
    uint32_t t = (256u * per_cluster + 2u) / 2u;
    return (total - reserved + t - 1u) / t;
}

int fat_format(const struct fat_io *card, uint32_t total_sectors, int (*tick)(int))
{
    enum { PART = 2048, ALIGN = 8192, MIN_CLUSTERS = 65525 };
    uint8_t b[512];
    io = card; mounted = 0; dir_at = fat_at = 0xFFFFFFFFu;
    if (!card->write || total_sectors < PART + 70000u) return -1;
    uint32_t total = total_sectors - PART;

    uint32_t per = total > 33554432u ? 64u : 32u;                /* big clusters keep the FAT (and the format time) small */
    while (per > 1 && total / per < 70000u) per >>= 1;
    uint32_t reserved = 32, fsz = fat32_sectors(total, reserved, per);
    if (total >= 2097152u)                                       /* start the data area on a 4 MiB boundary */
        for (int pass = 0; pass < 4; pass++) {
            uint32_t pad = (ALIGN - (PART + reserved + 2 * fsz) % ALIGN) % ALIGN;
            if (!pad) break;
            reserved += pad; fsz = fat32_sectors(total, reserved, per);
        }
    uint32_t clus = (total - reserved - 2 * fsz) / per;
    if (clus < MIN_CLUSTERS || clus > 0x0FFFFFF0u) return -2;

    f_done = 0; f_pct = -1; f_tick = tick; f_total = 2 * fsz + per + 33;
    int rc;
    uint32_t fat0 = PART + reserved, root = fat0 + 2 * fsz;

    for (uint32_t f = 0; f < 2; f++)                             /* both FATs: entries 0..2, rest empty */
        for (uint32_t i = 0; i < fsz; i++) {
            memset(b, 0, sizeof b);
            if (!i) { p32(b, 0x0FFFFFF8u); p32(b + 4, 0x0FFFFFFFu); p32(b + 8, 0x0FFFFFFFu); }
            if ((rc = fw(fat0 + f * fsz + i, b))) return rc;
        }
    for (uint32_t i = 0; i < per; i++) {                         /* root directory (cluster 2) with the volume label */
        memset(b, 0, sizeof b);
        if (!i) { memcpy(b, "DAVINCI    ", 11); b[11] = 0x08; p16(b + 24, 0x21); p16(b + 16, 0x21); p16(b + 18, 0x21); }
        if ((rc = fw(root + i, b))) return rc;
    }

    uint8_t boot[512];
    memset(boot, 0, sizeof boot);
    boot[0] = 0xEB; boot[1] = 0x58; boot[2] = 0x90; memcpy(boot + 3, "MSWIN4.1", 8);
    p16(boot + 11, 512); boot[13] = (uint8_t)per; p16(boot + 14, reserved); boot[16] = 2;
    boot[21] = 0xF8; p16(boot + 24, 63); p16(boot + 26, 255);
    p32(boot + 28, PART); p32(boot + 32, total); p32(boot + 36, fsz);
    p32(boot + 44, 2); p16(boot + 48, 1); p16(boot + 50, 6);
    boot[64] = 0x80; boot[66] = 0x29; p32(boot + 67, total_sectors * 2654435761u);
    memcpy(boot + 71, "DAVINCI    ", 11); memcpy(boot + 82, "FAT32   ", 8);
    boot[510] = 0x55; boot[511] = 0xAA;
    uint8_t info[512], sig[512];
    memset(info, 0, sizeof info); memset(sig, 0, sizeof sig);
    p32(info, 0x41615252u); p32(info + 484, 0x61417272u); p32(info + 488, clus - 1); p32(info + 492, 3); p32(info + 508, 0xAA550000u);
    sig[510] = 0x55; sig[511] = 0xAA;
    memset(b, 0, sizeof b);
    for (uint32_t i = 0; i < 32; i++) {                          /* reserved area: boot sector, FSInfo, and the backups at 6..8 */
        const uint8_t *src = i == 0 || i == 6 ? boot : i == 1 || i == 7 ? info : i == 2 || i == 8 ? sig : b;
        if ((rc = fw(PART + i, src))) return rc;
    }

    memset(b, 0, sizeof b);                                      /* partition table last: the card only looks formatted when it is */
    b[446 + 0] = 0x00; b[446 + 1] = 0xFE; b[446 + 2] = 0xFF; b[446 + 3] = 0xFF; b[446 + 4] = 0x0C;
    b[446 + 5] = 0xFE; b[446 + 6] = 0xFF; b[446 + 7] = 0xFF;
    p32(b + 446 + 8, PART); p32(b + 446 + 12, total);
    p32(b + 440, total_sectors ^ 0x5A5A1234u);
    b[510] = 0x55; b[511] = 0xAA;
    return fw(0, b);
}
