"""The recorder's half-band filters (decimate.h) on the host: levels, folding, piece borders, working in place."""
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest

CODE = r'''
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include "decimate.h"
#define N 8192u
static uint32_t raw[N], work[N + 300];
static decimate_t d;
static int part(uint32_t w, int q) { return (int32_t)(w << (q ? 12 : 22)) >> 22; }
/* A tone of `f` input rates and amplitude 400: the level of what comes out, in dB of what went in. */
static double level(double f, unsigned stages) {
    for (unsigned j = 0; j < N; j++) {
        const int i = lrint(400 * cos(2 * M_PI * f * j)), q = lrint(400 * sin(2 * M_PI * f * j));
        raw[j] = (i & 0x3ffu) | (q & 0x3ffu) << 10 | (j >> 6) << 20;
    }
    memcpy(work + 100, raw, sizeof(raw));
    decimate_start(&d);
    for (unsigned j = 0; j < N; j += DECIMATE_PIECE) decimate_piece(&d, work + 100 + j, work + 100 + (j >> stages), stages);
    double sum = 0;
    const unsigned n = N >> stages;
    for (unsigned j = 64; j < n; j++) {
        const double i = part(work[100 + j], 0), q = part(work[100 + j], 1);
        sum += i * i + q * q;
        assert(work[100 + j] >> 20 == (j << stages) >> 6); /* the gain index stays with its samples */
    }
    return 10 * log10(sum / (n - 64) / (400. * 400.) + 1e-9);
}
int main(void) {
    for (unsigned stages = 1; stages <= 2; stages++) {
        const double band = 1. / (1u << stages); /* the new sample rate */
        for (int sign = -1; sign <= 1; sign += 2) {
            for (double x = 0; x <= 0.321; x += 0.02) {
                const double l = level(sign * x * band, stages);
                if (fabs(l) > 0.1) { printf("pass %u %f %f\n", stages, x, l); return 1; }
            }
            for (double f = 0.68 * band; f <= 0.5; f += 0.0131) { /* what would fold into the middle 64 % */
                const double from = fabs(f / band - round(f / band)), l = level(sign * f, stages);
                if (from <= 0.32 && l > -43) { printf("stop %u %f %f\n", stages, f, l); return 1; }
            }
        }
        /* Full scale of either sign neither wraps nor leaks from I into Q. */
        for (int s = -1; s <= 1; s += 2) {
            for (unsigned j = 0; j < N; j++) work[j] = ((s < 0 ? -512 : 511) & 0x3ffu) | (s < 0 ? 511u : 0x200u) << 10;
            decimate_start(&d);
            for (unsigned j = 0; j < N; j += DECIMATE_PIECE) decimate_piece(&d, work + j, work + (j >> stages), stages);
            for (unsigned j = 64; j < N >> stages; j++) assert(part(work[j], 0) == (s < 0 ? -512 : 511) && part(work[j], 1) == (s < 0 ? 511 : -512));
        }
        /* The same, to a rounding, as a plain sum over the whole signal: no seam at the pieces, nothing overwritten too early. */
        srand(1);
        for (unsigned j = 0; j < N; j++) raw[j] = (uint32_t)rand() & 0xfffffu;
        memcpy(work, raw, sizeof(raw));
        decimate_start(&d);
        for (unsigned j = 0; j < N; j += DECIMATE_PIECE) decimate_piece(&d, work + j, work + (j >> stages), stages);
        static double in[2][N], out[2][N];
        for (int q = 0; q < 2; q++) for (unsigned j = 0; j < N; j++) in[q][j] = part(raw[j], q);
        unsigned n = N;
        for (unsigned stage = 0; stage < stages; stage++, n /= 2) {
            const int two = stage + 1 < stages;
            const int16_t *c = two ? decimate_short : decimate_long;
            const int pairs = two ? SHORT_PAIRS : LONG_PAIRS, old = 4 * pairs - 2;
            for (int q = 0; q < 2; q++) {
                for (unsigned k = 0; k < n / 2; k++) {
                    double v = 0;
                    for (int t = 0; t < pairs; t++) {
                        const int a = 2 * (int)k - old + 2 * pairs - 1 - (2 * t + 1), b = a + 2 * (2 * t + 1);
                        v += c[t] / 32768. * ((a >= 0 ? in[q][a] : 0) + (b >= 0 ? in[q][b] : 0));
                    }
                    const int m = 2 * (int)k - old + 2 * pairs - 1;
                    v = floor(v + 0.5 * (m >= 0 ? in[q][m] : 0) + 0.5);
                    out[q][k] = v > 511 ? 511 : v < -512 ? -512 : v;
                }
                memcpy(in[q], out[q], sizeof(in[q]));
            }
        }
        for (unsigned j = 0; j < n; j++) for (int q = 0; q < 2; q++) if (abs(part(work[j], q) - (int)in[q][j]) > 1) {
            printf("differs %u %u %d %f\n", stages, j, part(work[j], q), in[q][j]);
            return 1;
        }
    }
    return 0;
}
'''

class Decimate(unittest.TestCase):
    @unittest.skipUnless(shutil.which('cc'), 'Host C compiler unavailable')
    def test_filters(self):
        folder = Path(__file__).resolve().parents[1] / 'main/families/c5_c6_c61'
        with tempfile.TemporaryDirectory() as t:
            (Path(t) / 'a.c').write_text(CODE)
            subprocess.run(['cc', '-O2', '-Wall', '-Wextra', '-Werror', '-I', str(folder), '-o', f'{t}/a', f'{t}/a.c', '-lm'], check=True)
            r = subprocess.run([f'{t}/a'], capture_output=True, text=True)
            self.assertEqual(r.returncode, 0, r.stdout + r.stderr)

if __name__ == '__main__':
    unittest.main()
