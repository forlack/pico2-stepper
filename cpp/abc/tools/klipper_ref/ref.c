// Checks D's packing against Klipper's real compressor, on a PC.
// This file has no Klipper code, but it #includes Klipper's stepcompress.c (GPLv3).
// Keep Klipper's files OUTSIDE this project. See README.md in this folder.
#include "stepcompress.c"
#include <stdarg.h>
#include <time.h>
int main(int argc, char **argv) {
    double us = atof(argv[1]);
    long window = atol(argv[2]), most = atol(argv[3]);
    for (int f = 4; f < argc; f++) {
        FILE *in = fopen(argv[f], "r");
        size_t cap = 400000, n = 0;
        struct qstep *q = malloc(cap * sizeof(*q));
        unsigned long long *t = malloc(cap * sizeof(*t));
        int *d = malloc(cap * sizeof(*d));
        while (n < cap && fscanf(in, "%llu %d", &t[n], &d[n]) == 2) { q[n].clock32 = t[n]; n++; }
        fclose(in);
        struct stepcompress sc;
        memset(&sc, 0, sizeof(sc));
        sc.max_error = us * 150;
        size_t i = 0, packets = 0;
        long long bad = 0; double worst = 0;
        while (i < n) {
            size_t end = i;
            while (end < n && d[end] == d[i] && (long)(end - i) < window && t[end] - sc.last_step_clock < (1u << 28)) end++;
            struct step_move m = { t[i] - sc.last_step_clock, 1, 0 };
            if (end > i + 1) {
                sc.queue = q; sc.queue_pos = q + i; sc.queue_next = q + end;
                if (end - i > most) sc.queue_next = q + i + most;
                m = compress_bisect_add(&sc);
            }
            long long at = sc.last_step_clock, gap = m.interval;
            for (int j = 0; j < m.count; j++) {
                at += gap; gap += m.add;
                double e = ((long long)t[i + j] - at) / 150.0;
                if (e > worst) worst = e;
                if (e < -0.01 || e > us + 0.02) bad++;
            }
            sc.last_step_clock = at; i += m.count; packets++;
        }
        const char *name = strrchr(argv[f], '/') + 1;
        printf("%-14s %8zu steps %7zu packets (%.0f each), earliest %.2f us, %lld bad\n", name, n, packets, (double)n / packets, worst, bad);
        free(q); free(t); free(d);
    }
    return 0;
}
