#include <stdlib.h>
#include <string.h>
#include "job.h"

static struct fat_file file;
static uint8_t chunk[128];
static unsigned cn, ci;
static uint32_t size, consumed, started, base;
static int layer, layers;
static long total_s, done_s;

int job_start(const struct fat_entry *e, uint32_t now_ms)
{
    fat_open(&file, e);
    cn = ci = 0; size = e->size; consumed = 0; started = now_ms; base = 0; layer = layers = 0; total_s = done_s = 0;
    return size ? 0 : -1;
}

int job_line(char line[96])
{
    unsigned n = 0;
    for (;;) {
        if (ci >= cn) {
            int got = fat_read(&file, chunk, sizeof chunk);
            if (got < 0) return -1;
            if (got == 0) { line[n] = 0; return n ? 1 : 0; }
            cn = (unsigned)got; ci = 0;
        }
        char c = (char)chunk[ci++];
        consumed++;
        if (c == '\n') { line[n] = 0; return 1; }
        if (c != '\r' && n < 95) line[n++] = c;       /* longer lines are cut, the rest is dropped */
    }
}

static int num(const char *s) { return (int)strtol(s, 0, 10); }

void job_note(const char *line)
{
    if (line[0] != ';') return;
    if (!strncmp(line, ";TIME:", 6)) total_s = num(line + 6);              /* Cura's own estimate */
    else if (!strncmp(line, ";TIME_ELAPSED:", 14)) done_s = num(line + 14);
    else if (!strncmp(line, ";LAYER:", 7)) layer = num(line + 7) + 1;           /* Cura counts from 0 */
    else if (!strncmp(line, ";LAYER_COUNT:", 13)) layers = num(line + 13);
    else if (!strncmp(line, ";LAYER_CHANGE", 13)) layer++;                  /* PrusaSlicer, SuperSlicer */
    else if (!strncmp(line, "; layer ", 8)) layer = num(line + 8);          /* Simplify3D */
    else if (!strncmp(line, "; total layers count = ", 23)) layers = num(line + 23);
}

int job_percent(void) { return size ? (int)((uint64_t)consumed * 100u / size) : 0; }
int job_layer(void) { return layer; }
int job_layers(void) { return layers; }

/* Time left, from the speed since the clock was (re)started: the first minutes spent heating the nozzle must not count
 * as printing time, so the main loop calls job_rebase() when each M109 wait ends. */
void job_rebase(uint32_t now) { started = now; base = consumed; }

long job_eta_s(uint32_t now)
{
    if (total_s > 0) return total_s > done_s ? total_s - done_s : 0;
    uint32_t span = size > base ? size - base : 0, got = consumed - base;
    uint32_t per_mille = span ? (uint32_t)((uint64_t)got * 1000u / span) : 0;
    uint32_t elapsed = (now - started) / 1000u;
    if (per_mille < 10 || elapsed < 10) return -1;
    return (long)((uint64_t)elapsed * (size - consumed) / got);
}
