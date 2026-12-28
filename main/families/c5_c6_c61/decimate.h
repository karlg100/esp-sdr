/* Lower sample rates than the dump engine has: 4 MS/s halved once or twice by half-band filters. Plain C, no hardware
 * (tests/test_decimate.py). Samples are the engine's words: 10-bit I and -Q in bits 0-19, the gain index above. */
#pragma once
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#ifndef DECIMATE_HOT
#define DECIMATE_HOT
#endif

#define DECIMATE_PIECE 64u /* samples taken at a time */

/* In 1/1024. Every second tap of a half-band filter is zero and the middle one is a half. The first stage of two only has to keep the
 * second one's band clean, so it is short. The last: flat within 0.04 dB over the middle 64 % of the new band, and what folds
 * back into that part is 45 dB down or more. */
#define SHORT_PAIRS 2u
#define LONG_PAIRS  4u
static const int16_t decimate_short[SHORT_PAIRS] = {297, -41};
static const int16_t decimate_long[LONG_PAIRS] = {318, -83, 29, -8};

enum { OLD_SHORT = 4 * SHORT_PAIRS - 2, OLD_LONG = 4 * LONG_PAIRS - 2 };
typedef struct {
    uint32_t first[OLD_SHORT], last[OLD_LONG]; /* the newest inputs, for the next piece */
    uint32_t x[OLD_LONG + DECIMATE_PIECE], y[OLD_SHORT + DECIMATE_PIECE]; /* scratch: too much for a small stack */
} decimate_t;

/* Two lanes in a word: I + 512 from bit 0 and -Q + 512 from bit 21. One addition adds both, and so does one product, spread over 64 bits. */
static inline uint32_t decimate_open(uint32_t w) {
    w ^= 0x80200u;
    return (w & 0x3ffu) | (w << 11 & 0x7fe00000u);
}

/* DECIMATE_PIECE words at once. */
static inline __attribute__((always_inline)) void decimate_open_all(uint32_t *to, const uint32_t *from) {
    for (const uint32_t *end = from + DECIMATE_PIECE; from < end; from += 4, to += 4) {
        const uint32_t a = from[0], b = from[1], c = from[2], d = from[3];
        to[0] = decimate_open(a);
        to[1] = decimate_open(b);
        to[2] = decimate_open(c);
        to[3] = decimate_open(d);
    }
}

/* n inputs in x, after 4 * pairs - 2 older ones; n / 2 outputs: with `top` the engine's words again, else as decimate_open() makes them.
 *
 * A tap is multiplied by 2^11 beforehand. The low word of its product with a sum then holds I's part from bit 11, and what overflows is
 * -Q's; the high word is -Q's part, rounded down. So I ends up in 1/2^21 and -Q in 1/1024 of a unit. I has 256 added, as it
 * can come out below 0 before it is limited.
 * There are 60 CPU cycles for each sample of the engine, for everything: `pairs` is a constant, and the loop over it unrolled. */
static inline __attribute__((always_inline)) void decimate_half(const uint32_t *x, uint32_t *out, unsigned n, const int16_t *taps, unsigned pairs, const uint32_t *top) {
    const unsigned middle = 2 * pairs - 1;
    const uint32_t flip = top ? (*top & 0xfff00000u) ^ 0x80200u : 0;
    int32_t c[LONG_PAIRS];
    for (unsigned k = 0; k < pairs; k++) c[k] = taps[k] * 2048;
    for (const uint32_t *end = x + n; x < end; x += 2) {
        const uint32_t m = x[middle];
        uint32_t low = (m << 20) + (256u << 21) + (1u << 20);
        int32_t high = (int32_t)(m >> 21 << 9) + 512;
#pragma GCC unroll 8
        for (unsigned k = 0; k < pairs; k++) {
            const uint32_t s = x[middle - 1 - 2 * k] + x[middle + 1 + 2 * k];
            low += s * (uint32_t)c[k];
            high += (int32_t)(((int64_t)c[k] * (uint64_t)s) >> 32);
        }
        int32_t i = (int32_t)(low >> 21) - 256, q = high >> 10;
        if (__builtin_expect((uint32_t)i > 1023, 0)) i = i < 0 ? 0 : 1023;
        if (__builtin_expect((uint32_t)q > 1023, 0)) q = q < 0 ? 0 : 1023;
        *out++ = top ? ((uint32_t)i | (uint32_t)q << 10) ^ flip : (uint32_t)i | (uint32_t)q << 21;
    }
}

/* DECIMATE_PIECE samples at `from` become a half (stages 1) or a quarter (stages 2) of them at `to`, which may be the same place
 * or before it. The gain index is that of the first sample, for all of them. */
DECIMATE_HOT __attribute__((noinline)) static void decimate_piece(decimate_t *d, const uint32_t *from, uint32_t *to, unsigned stages) {
    uint32_t *const x = d->x, *const y = d->y;
    unsigned n = DECIMATE_PIECE;
    if (stages == 2) {
        memcpy(y, d->first, sizeof(d->first));
        decimate_open_all(y + OLD_SHORT, from);
        memcpy(d->first, y + n, sizeof(d->first));
        decimate_half(y, x + OLD_LONG, n, decimate_short, SHORT_PAIRS, NULL);
        n /= 2;
    } else
        decimate_open_all(x + OLD_LONG, from);
    memcpy(x, d->last, sizeof(d->last)); /* x is a copy, so writing to `to` disturbs nothing */
    memcpy(d->last, x + n, sizeof(d->last));
    decimate_half(x, to, n, decimate_long, LONG_PAIRS, from);
}

/* Before the first piece: as if silence came before (a DC level of nothing). */
static inline void decimate_start(decimate_t *d) {
    for (unsigned j = 0; j < OLD_SHORT; j++) d->first[j] = 0x40000200u;
    for (unsigned j = 0; j < OLD_LONG; j++) d->last[j] = 0x40000200u;
}
