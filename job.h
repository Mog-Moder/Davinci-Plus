/* Print job: reads G-code lines from an SD file and tracks layer / percent / time left. Portable. */
#ifndef JOB_H
#define JOB_H
#include <stdint.h>
#include "fat.h"
int  job_start(const struct fat_entry *e, uint32_t now_ms);   /* 0 ok */
int  job_line(char line[96]);          /* 1 = got a line, 0 = end of file, -1 = read error */
void job_note(const char *line);       /* feed every line: picks up layer markers */
int  job_percent(void);
int  job_layer(void);                  /* 0 = none seen yet */
int  job_layers(void);                 /* 0 = unknown */
long job_eta_s(uint32_t now_ms);       /* -1 = not known yet */
void job_rebase(uint32_t now_ms);      /* restart the speed measurement (after waiting for the nozzle to heat) */
#endif
