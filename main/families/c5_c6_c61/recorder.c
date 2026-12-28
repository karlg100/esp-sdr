/* Gap-free I/Q recorder for the ESP32-C5: SRAM bank rotation -> packing and squelch -> FIFO -> USB or SPI.
 *
 * A snapshot (CAP16) fills 16,380 samples of SRAM, stops, and spends ~45 ms on USB: it hears 2-8 % of the time. Here the
 * dump engine never stops. It writes a 16,384-sample ring, and the memory behind the ring is swapped every 8192 samples
 * between two banks, so one half is processed while the other fills:
 *
 *   ring index   0    256                      8448                    16384
 *                |-A--|--------- bank B --------|--------- bank A --------|   (A also takes the first 256 after the wrap)
 *
 * Bank A is the snapshot bank (0x40820000, reserved anyway). Bank B is the start of the next 128 KiB block. The engine owns
 * whole blocks, so while it writes B the CPU also loses the heap, most stacks and the ROM's data in that block (it cannot
 * touch them, they are not overwritten). That is why everything used during a run lives below 0x40820000 or in PSRAM, the
 * task has its own static stack there, and interrupts stay masked. Bank B's reservation (40 KiB) covers the 8192 samples
 * plus the largest lateness accepted; a later switch is a failure, and one late enough to have hit the heap restarts the chip.
 *
 * Sentinel words around each expected switch point locate the exact first and last sample of every half. Each half must
 * start exactly where the previous one ended, which proves that no sample was lost (same method as ring_capture.c).
 *
 * Each finished half is cut into 64-sample blocks. With a squelch level, only blocks above it (and two either side) are
 * kept; without one, everything is. Kept blocks are packed to 8-bit I/Q in place and moved by DMA into a FIFO in PSRAM,
 * which USB drains at its own pace meanwhile. With 4 bits a sample, every block gets its own step size, taken from its largest
 * value, so a weak burst on its own keeps its detail and only what is weak beside something strong gets coarser. When the FIFO is full, frames are dropped and counted, never blocked on.
 *
 * Without PSRAM the FIFO is what is left of SRAM below 0x40820000, some 24 KiB: enough to bridge a few milliseconds, so the way
 * out has to keep up. For that the 4 MS/s stream can be halved once or twice before the squelch (decimate.h).
 *
 * With a second frequency the receiver follows a link that sends its packets on two in turn. The engine keeps running, so the
 * sample numbers go on; only the synthesizer changes (lo_hop.c). See follow() for when. */
#include "recorder.h"
#include <inttypes.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "burst_serial.h"
#include "esp_attr.h"
#include "esp_cache.h"
#include "esp_cpu.h"
#include "esp_heap_caps.h"
#include "esp_heap_caps_init.h"
#include "esp_memory_utils.h"
#if CONFIG_SPIRAM
#include "esp_psram.h"
#endif
#include "esp_rom_sys.h"
#include "esp_private/gdma.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "hal/ahb_dma_ll.h"
#include "hal/dma_types.h"
#include "hal/usb_serial_jtag_ll.h"
#include "heap_memory_layout.h"
#include "soc/soc.h"
#include "soc/timer_group_struct.h"
#include "spectrum.h"
#include "spi_link.h"
#define DECIMATE_HOT IRAM_ATTR
#include "decimate.h"

#define BANK_A       0x40820000u
#define BANK_B       0x40840000u
#define BANK_B_WORDS 10240u
SOC_RESERVE_MEMORY_REGION(BANK_B, BANK_B + BANK_B_WORDS * 4u, c5_rec_bank);
/* From the end of the static data to the engine's first bank: the FIFO without PSRAM. With PSRAM it goes back to the heap. */
extern uint8_t _heap_start;
#define LOW_END BANK_A
SOC_RESERVE_MEMORY_REGION((intptr_t)&_heap_start, LOW_END, c5_rec_low);

#define RING       16384u
#define RING_MASK  (RING - 1u)
#define HALF       8192u
#define TARGET_B   256u           /* A -> B: ring index of the switch */
#define TARGET_A   (256u + HALF)  /* B -> A */
#define LATE_LIMIT 768u
#define GUARD      (LATE_LIMIT + 64u) /* sentinel window after each switch point */
#define PREPARE_CYCLES 8000 /* reserved before a switch: one work slice and prepare_bank() */
#define SENTINEL   0xA5C33C5Au

#define BLK        64u /* samples per squelch block */
#define PAD        2u  /* blocks kept before and after a hot one */
/* Longest frame in blocks, by rate code. A frame has to reach PSRAM before its bank leaves, so the fast rates need short ones. */
static const uint8_t frame_blks[] = {0, 0, 16, 32, 32, 32, 32, 32};
/* Every how manyth sample the squelch looks at: 8 at 20 MS/s, where there is no time for 4. */
static const uint8_t power_step[] = {0, 0, 8, 4, 4, 4, 4, 4};
#define MAX_BLKS   ((HALF + LATE_LIMIT + 64u + (PAD + 1u) * BLK) / BLK + 1u)
#define SCALES     12u  /* step sizes for 4-bit samples: 2 * sqrt(2)^k, in units of the 10-bit samples */
#define DMA_CYCLES_PER_BYTE 9 /* to PSRAM at 80 MHz quad: about 35 MB/s, with margin */
#define DMA_LIMIT   (CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ * 500u) /* cycles: 0.5 ms */
#define DMA_RETRIES 20u
#define STASH      ((PAD + 1u) * BLK)
#define FIFO_LEAST 12288u /* two small SPI blocks and the longest frame */

#define DUMP_CTRL   0x600a9004u
#define DUMP_MODE   0x600a9008u /* write index in the low bits */
#define DUMP_WRITER 0x600a900cu
#define DUMP_PACK   0x600a9018u
#define OWNER       0x60095004u
#define OWNER_MASK  0x10f00u /* bits 8-11: 128 KiB blocks lent to the engine; bit 16: +64 KiB */
#define CTRL_RING   (BIT(17) | RING)

typedef struct __attribute__((packed, aligned(4))) {
    char magic[4];    /* "IQR1"; "IQR4": 4-bit samples, and a frame_t's scales come before the payload */
    uint32_t seq;     /* frames, including dropped ones */
    uint64_t index;   /* sample number since the start of the run */
    uint16_t samples; /* I, -Q pairs that follow */
    uint8_t gain;     /* gain index of the first sample */
    uint8_t flags;    /* bit 0: samples before this frame were lost (not merely below the squelch), bit 1: second frequency */
    uint32_t sum;     /* sum of the payload's little-endian 32-bit words */
    uint32_t lost;    /* samples lost so far (FIFO full or too little CPU time) */
    uint32_t spare;
} rec_header_t;
_Static_assert(sizeof(rec_header_t) == 32, "REC header layout");

typedef struct {
    rec_header_t h;
    uint8_t scale[32]; /* one a block, 4-bit samples only */
} frame_t;

/* A 4-bit scale: code = (sample * mul / 1024 + bias) / 256, limited to 0-15. */
typedef struct {
    int32_t mul, bias_i, bias_q;
    uint32_t limit; /* square of the largest value it is meant for */
    uint32_t add, over; /* fast way, for steps that are powers of two: see block_pack4() */
    unsigned shift;     /* 0: not possible */
} scale_t;

typedef struct {
    unsigned rate, hz, bits;
    unsigned stages; /* halvings after the engine, which then runs at 4 MS/s */
    unsigned burst; /* blocks to keep of each burst, 0 = all */
    unsigned link;  /* 0: USB, 1: SPI, 2: SPI with early data */
    uint64_t want; /* samples, 0 = until the host sends a byte */
    uint32_t threshold[2]; /* for block_power(), 0 = keep everything; by frequency */
    int dc_i[2], dc_q[2];
    /* second frequency, times in samples */
    unsigned mhz2;            /* 0: none */
    uint32_t period, longest; /* from packet to packet; from a packet's start to the hop */
    uint32_t packet;          /* a burst at least this long is a packet; 0: hop every `period`, whatever is on the air */
    uint32_t settle;          /* left out after a hop */
} rec_config_t;

#define HOPS   8u /* hops remembered until the samples around them are processed */
#define MISSES 6u /* packets not heard until it waits for the next one */
#define B_HOT  1u
#define B_KEEP 2u
#define B_SCALE(h) ((h) >> 2 & 15u)
#define B_TWO  64u  /* second frequency */
#define B_VOID 128u /* the synthesizer was settling */

enum { FAIL_NONE, FAIL_LATE, FAIL_START, FAIL_END, FAIL_HOST, FAIL_STALL, FAIL_DMA };
enum { ST_IDLE, ST_POWER, ST_SELECT, ST_PACK, ST_READY, ST_DECIMATE };
enum { DMA_IDLE, DMA_STORE, DMA_FETCH };

/* Everything touched while the radio owns bank B's block. Borrowed from the spectrum command's static work area. */
typedef struct {
    StackType_t stack[2560];
    StaticTask_t tcb;
    uint32_t stash[STASH];
    union { /* one way out per recording */
        uint8_t tx[2][512] __attribute__((aligned(32)));
        spi_link_t link;
    };
    frame_t head[2] __attribute__((aligned(32)));
    dma_descriptor_t out[3], in[4];
    uint8_t hot[MAX_BLKS + PAD + 2]; /* B_... */
    rec_config_t cfg;
    scale_t scale[2][SCALES];
    /* second frequency */
    lo_hop_t lo[2];
    uint64_t hop_at[HOPS], next_hop, start; /* start: of the burst being followed */
    unsigned hops, two, misses, hop_max;
    bool locked, cut, told; /* cut: the burst was under way when the receiver came; told: follow() knows about it */
    unsigned still;
    /* result */
    uint32_t fail, detail, units, late_max, frames, slice_max, lost, fifo_max, unfinished;
    uint64_t index, kept, elapsed_us, sent;
    /* decimation: the half as received, and what was left over for the next one */
    decimate_t dec;
    uint32_t carry[DECIMATE_PIECE];
    uint32_t *raw;
    unsigned raw_n, raw_at, carry_n;
    bool by_host, heap_hit;
    /* half in process */
    uint32_t *p;
    uint8_t *packed;
    uint64_t p_index;
    unsigned state, blks, decide, at, stash_n, hang, lost_pending, run, quiet;
    bool staged; /* a packed frame waits for the DMA */
    unsigned f_first, f_blks, f_done, f_gain, head_i;
    uint32_t f_sum, seq;
    /* FIFO */
    uint32_t fifo_head, fifo_tail, fifo_used, store_bytes, fetch_bytes;
    unsigned dma, dma_retries;
    uint32_t dma_start;
    uint64_t cycles[5]; /* cycles: by state, and USB with DMA polling */
    int32_t cycles_left; /* until this half must be handed back */
    unsigned tx_len[2], tx_pos, tx_i, tx_fill;
    int64_t progress, flush_at;
} rec_t;
_Static_assert(sizeof(rec_t) <= 8192, "must fit the spectrum's scratch memory");

static const recorder_hooks_t *hook;
static rec_t *R;
static uint8_t *fifo;
static uint32_t fifo_size;
static unsigned spi_block; /* spi_block: small if the FIFO is */
static gdma_channel_handle_t dma_tx, dma_rx;
static int dma_ch;
static SemaphoreHandle_t finished;

static void reply(const char *s) { (void)burst_serial_send(s, strlen(s)); }
bool recorder_available(void) { return fifo != NULL; }

void *recorder_spare(size_t bytes) { return fifo && !esp_ptr_external_ram(fifo) && fifo_size >= bytes ? fifo : NULL; }

/* ---- DMA between SRAM and PSRAM; polled, one transfer at a time ---- */

static void dma_link(dma_descriptor_t *d, void *buffer, unsigned bytes, bool last) {
    d->dw0.size = bytes;
    d->dw0.length = bytes;
    d->dw0.err_eof = 0;
    d->dw0.suc_eof = last;
    d->dw0.owner = DMA_DESCRIPTOR_BUFFER_OWNER_DMA;
    d->buffer = buffer;
    d->next = last ? NULL : d + 1;
}

static void dma_go(void) {
    R->dma_start = esp_cpu_get_cycle_count();
    ahb_dma_ll_rx_reset_channel(&AHB_DMA, dma_ch);
    ahb_dma_ll_tx_reset_channel(&AHB_DMA, dma_ch);
    ahb_dma_ll_rx_clear_interrupt_status(&AHB_DMA, dma_ch, UINT32_MAX);
    __asm__ volatile("fence rw, rw" ::: "memory");
    ahb_dma_ll_rx_set_desc_addr(&AHB_DMA, dma_ch, (uint32_t)R->in);
    ahb_dma_ll_tx_set_desc_addr(&AHB_DMA, dma_ch, (uint32_t)R->out);
    ahb_dma_ll_rx_start(&AHB_DMA, dma_ch);
    ahb_dma_ll_tx_start(&AHB_DMA, dma_ch);
}

/* Descriptors for `bytes` of the FIFO from offset `at`, wrapping, each at most 4064 bytes. */
static void fifo_chain(dma_descriptor_t *d, uint32_t at, uint32_t bytes) {
    while (bytes) {
        uint32_t n = bytes > 4064 ? 4064 : bytes;
        if (n > fifo_size - at) n = fifo_size - at;
        bytes -= n;
        dma_link(d++, fifo + at, n, !bytes);
        at = at + n == fifo_size ? 0 : at + n;
    }
}

static void dma_poll(void) {
    if (R->dma == DMA_IDLE) return;
    if (!(ahb_dma_ll_rx_get_interrupt_status(&AHB_DMA, dma_ch, true) & GDMA_LL_EVENT_RX_SUC_EOF)) {
        if (esp_cpu_get_cycle_count() - R->dma_start > DMA_LIMIT && R->dma_retries < DMA_RETRIES) { /* a transfer takes 0.15 ms at most */
            R->dma_retries++;
            for (dma_descriptor_t *d = R->in; d; d = d->next) d->dw0.owner = DMA_DESCRIPTOR_BUFFER_OWNER_DMA;
            for (dma_descriptor_t *d = R->out; d; d = d->next) d->dw0.owner = DMA_DESCRIPTOR_BUFFER_OWNER_DMA;
            dma_go();
        }
        return;
    }
    if (R->dma == DMA_STORE) {
        if (!R->fifo_used) R->progress = esp_timer_get_time(); /* the host-stall clock starts with something to read */
        R->fifo_used += R->store_bytes;
        if (R->fifo_used > R->fifo_max) R->fifo_max = R->fifo_used;
    } else {
        R->tx_len[R->tx_fill] = R->fetch_bytes;
        R->tx_fill ^= 1;
        R->fifo_used -= R->fetch_bytes;
    }
    R->dma = DMA_IDLE;
}

/* ---- FIFO -> USB ---- */

static void usb_poll(void) {
    if (R->dma == DMA_IDLE && !R->staged && R->fifo_used && !R->tx_len[R->tx_fill]) {
        uint32_t n = R->fifo_used > sizeof(R->tx[0]) ? sizeof(R->tx[0]) : R->fifo_used;
        fifo_chain(R->out, R->fifo_tail, n);
        dma_link(R->in, R->tx[R->tx_fill], n, true);
        R->fetch_bytes = n;
        R->fifo_tail = (R->fifo_tail + n) % fifo_size;
        R->dma = DMA_FETCH;
        dma_go();
    }
    unsigned n = R->tx_len[R->tx_i];
    if (!n || !usb_serial_jtag_ll_txfifo_writable()) return; /* writable: room for a whole packet */
    n -= R->tx_pos;
    if (n > 64) n = 64;
    const uint8_t *s = R->tx[R->tx_i] + R->tx_pos;
    for (const uint8_t *end = s + n; s < end; s++) USB_SERIAL_JTAG.ep1.val = *s;
    R->tx_pos += n;
    R->sent += n;
    R->progress = esp_timer_get_time();
    const bool chunk_done = R->tx_pos == R->tx_len[R->tx_i];
    if (n < 64 || (chunk_done && !R->fifo_used)) usb_serial_jtag_ll_txfifo_flush(); /* a full packet leaves by itself */
    if (chunk_done) {
        R->tx_len[R->tx_i] = R->tx_pos = 0;
        R->tx_i ^= 1;
    }
}

/* ---- FIFO -> SPI ---- */

#define FLUSH_US 20000 /* a block goes out part full after this long */

static void spi_poll(void) {
    spi_link_t *l = &R->link;
    if (l->armed) {
        const int state = spi_link_poll(l);
        if (state == SPI_LINK_WAITING) return;
        if (state == SPI_LINK_SENT) {
            R->fifo_tail = (R->fifo_tail + l->bytes) % fifo_size;
            R->fifo_used -= l->bytes;
            R->sent += l->bytes;
            R->progress = esp_timer_get_time();
            R->flush_at = R->progress + FLUSH_US;
        } else { /* cut: the same block again, even if more has come in since */
            spi_link_arm(l, fifo, fifo_size, R->fifo_tail, l->bytes);
            return;
        }
    }
    if (!R->fifo_used) return;
    const uint32_t payload = l->block - SPI_LINK_HEADER;
    if (R->fifo_used < payload && esp_timer_get_time() < R->flush_at) return;
    spi_link_arm(l, fifo, fifo_size, R->fifo_tail, R->fifo_used < payload ? R->fifo_used : payload);
}

static void out_poll(void) {
    if (R->cfg.link) spi_poll();
    else usb_poll();
}

/* ---- samples ---- */

/* Sum of |x|^2 over every step-th sample of a block, less the DC offset. */
IRAM_ATTR __attribute__((noinline)) static uint32_t block_power(const uint32_t *p, unsigned step, int dc_i, int dc_q) {
    uint32_t sum = 0;
    for (const uint32_t *end = p + BLK; p < end; p += step) {
        uint32_t w = *p;
        int32_t i = ((int32_t)(w << 22) >> 22) - dc_i, q = ((int32_t)(w << 12) >> 22) - dc_q;
        sum += (uint32_t)(i * i) + (uint32_t)(q * q);
    }
    return sum;
}

/* 8-bit I, -Q pairs, as CAP16 sends them. In place: the output never catches up with the input. */
IRAM_ATTR __attribute__((noinline)) static uint32_t block_pack(const uint32_t *p, uint32_t *out) {
    uint32_t sum = 0;
    for (const uint32_t *end = p + BLK; p < end; p += 4, out += 2) {
        uint32_t a = p[0], b = p[1], c = p[2], d = p[3];
        uint32_t x = ((a >> 2) & 0xffu) | ((a >> 4) & 0xff00u) | ((b << 14) & 0xff0000u) | ((b << 12) & 0xff000000u);
        uint32_t y = ((c >> 2) & 0xffu) | ((c >> 4) & 0xff00u) | ((d << 14) & 0xff0000u) | ((d << 12) & 0xff000000u);
        out[0] = x;
        out[1] = y;
        sum += x + y;
    }
    return sum;
}

/* As block_power(), and the square of the largest value looked at. */
IRAM_ATTR __attribute__((noinline)) static uint32_t block_level(const uint32_t *p, unsigned step, int dc_i, int dc_q, uint32_t *peak) {
    uint32_t sum = 0, top = 0;
    for (const uint32_t *end = p + BLK; p < end; p += step) {
        uint32_t w = *p;
        int32_t i = ((int32_t)(w << 22) >> 22) - dc_i, q = ((int32_t)(w << 12) >> 22) - dc_q;
        uint32_t a = i * i, b = q * q;
        sum += a + b;
        if (a > top) top = a;
        if (b > top) top = b;
    }
    *peak = top;
    return sum;
}

/* 4-bit I (low half of the byte) and -Q. In place.
 *
 * Fast way, both values at once: flip the sign bits, so that each 10-bit field holds sample + 512, and add 512 + 8 steps - DC
 * to each. A sample in range then carries out of its field exactly once (`add` allows for I's carry into -Q) and leaves
 * code * step + rest, so the code is four bits of the field. Anything above them (`over`) means out of range: those four samples
 * go the slow way, with limits. */
IRAM_ATTR __attribute__((noinline)) static uint32_t block_pack4(const uint32_t *p, uint32_t *out, const scale_t *s) {
    const int32_t mul = s->mul, bi = s->bias_i, bq = s->bias_q;
    const uint32_t add = s->add, over = s->over;
    const unsigned shift = s->shift;
    uint32_t sum = 0;
    /* Slow way. A sample's 10 bits at the top of the word are the sample times 2^22, so the high word of the product is
     * sample * mul / 1024. Below -Q sit the bits of I, less than one unit. */
#define HIGH(x) ((int32_t)(((int64_t)(int32_t)(x) * mul) >> 32))
#define LIMIT(c) do { if ((uint32_t)(c) > 15) (c) = (c) < 0 ? 0 : 15; } while (0)
#define CODE(x, w) do { int32_t i = (HIGH((w) << 22) + bi) >> 8, q = (HIGH((w) << 12) + bq) >> 8; LIMIT(i); LIMIT(q); (x) = i | q << 4; } while (0)
    /* Two samples 16 bits apart: their codes are at 0 and 16 (I), 10 and 26 (-Q) once shifted. */
#define PAIR(v, w) (((v) >> shift & 0x3fff) | (w) >> shift << 16)
#define CODES(x) (((x) & 0x000f000fu) | ((x) >> 6 & 0x00f000f0u))
    for (const uint32_t *end = p + BLK; p < end; p += 4) {
        uint32_t a = p[0], b = p[1], c = p[2], d = p[3], x, y;
        if (shift) {
            const uint32_t e = (a ^ 0x80200u) + add, f = (b ^ 0x80200u) + add, g = (c ^ 0x80200u) + add, h = (d ^ 0x80200u) + add;
            if (__builtin_expect(!((e | f | g | h) & over), 1)) {
                x = PAIR(e, g);
                y = PAIR(f, h);
                x = CODES(x) | CODES(y) << 8;
                *out++ = x;
                sum += x;
                continue;
            }
        }
        CODE(x, a);
        CODE(y, b);
        x |= y << 8;
        CODE(y, c);
        x |= y << 16;
        CODE(y, d);
        x |= y << 24;
        *out++ = x;
        sum += x;
    }
#undef PAIR
#undef CODES
#undef CODE
#undef LIMIT
#undef HIGH
    return sum;
}

/* Codes 0 to 15 stand for -7.5 to 7.5 steps. The squelch looks at every fourth sample only, so leave 15 % above its peak. */
static void make_scales(scale_t *s, int dc_i, int dc_q) {
    for (unsigned k = 0; k < SCALES; k++, s++) {
        const float step = 2 * powf(2, k / 2.0f), top = 8 * step / 1.15f;
        s->mul = lrintf(262144 / step);
        s->bias_i = lrintf(2048 - dc_i * 256 / step);
        s->bias_q = lrintf(2048 - dc_q * 256 / step);
        s->limit = k >= SCALES - 2 ? UINT32_MAX : (uint32_t)(top * top);
        s->shift = 0;
        const int eight = 16 << k / 2, off_i = 512 + eight - dc_i, off_q = 512 + eight - dc_q - 1; /* -1: I's carry */
        if (k & 1 || eight >= 512 || off_i < 0 || off_i > 1023 || off_q < 0 || off_q > 1023) continue; /* no spare bits to see an overflow */
        s->shift = 1 + k / 2;
        s->add = off_i | off_q << 10;
        s->over = (1024 - 2 * eight) * 1025u;
    }
}

static void lose(uint32_t samples) {
    R->lost += samples;
    R->lost_pending = 1;
}

/* Start on the next run of kept blocks, or finish the half. */
static void next_frame(void) {
    while (R->at < R->decide && !(R->hot[R->at] & B_KEEP)) R->at++;
    if (R->at >= R->decide) {
        R->state = ST_READY;
        return;
    }
    unsigned n = 1;
    while (n < frame_blks[R->cfg.rate] && R->at + n < R->decide && (R->hot[R->at + n] & B_KEEP) &&
           !((R->hot[R->at + n] ^ R->hot[R->at]) & B_TWO)) n++;
    R->f_first = R->at;
    R->f_blks = n;
    R->f_done = 0;
    R->f_sum = 0;
    R->f_gain = R->p[R->f_first * BLK] >> 20; /* now: packing overwrites it */
    R->at += n;
}

static void give_up(void) {
    unsigned rest = R->decide;
    if (R->state == ST_READY) return;
    if (R->state == ST_DECIMATE) { /* the numbering goes on without this half */
        const unsigned n = R->raw_n >> R->cfg.stages;
        lose(R->stash_n + n);
        R->index += n;
        R->stash_n = 0;
        R->unfinished++;
        R->state = ST_READY;
        return;
    }
    if (R->state == ST_PACK) {
        rest = R->f_blks;
        for (unsigned j = R->at; j < R->decide; j++) rest += (R->hot[j] & B_KEEP) != 0;
    }
    lose(rest * BLK);
    R->unfinished++;
    R->staged = false;
    R->state = ST_READY;
}

static void store_frame(void) {
    const bool four = R->cfg.bits == 4;
    const unsigned samples = R->f_blks * BLK, bytes = four ? samples : samples * 2;
    const unsigned head = four ? sizeof(frame_t) : sizeof(rec_header_t), total = bytes + head;
    if (R->cycles_left < (int32_t)(total * DMA_CYCLES_PER_BYTE + 2000)) { /* the bank would leave mid-transfer */
        give_up();
        return;
    }
    if (fifo_size - R->fifo_used < total) {
        lose(samples);
        R->seq++;
    } else {
        frame_t *f = &R->head[R->head_i ^= 1];
        if (four) {
            const uint32_t *w = (const uint32_t *)f->scale;
            for (unsigned j = 0; j < sizeof(f->scale); j++) f->scale[j] = j < R->f_blks ? B_SCALE(R->hot[R->f_first + j]) : 0;
            __asm__ volatile("" ::: "memory");
            for (unsigned j = 0; j < sizeof(f->scale) / 4; j++) R->f_sum += w[j];
        }
        f->h = (rec_header_t){.magic = {'I', 'Q', 'R', four ? '4' : '1'},
                            .seq = R->seq++,
                            .index = R->p_index + R->f_first * BLK,
                            .samples = samples,
                            .gain = R->f_gain,
                            .flags = R->lost_pending | (R->hot[R->f_first] & B_TWO ? 2 : 0),
                            .sum = R->f_sum,
                            .lost = R->lost};
        R->lost_pending = 0;
        uint8_t *src = R->packed + R->f_first * (four ? BLK : BLK * 2);
        dma_link(&R->out[0], f, head, false);
        if (bytes > 4064) {
            dma_link(&R->out[1], src, 4064, false);
            dma_link(&R->out[2], src + 4064, bytes - 4064, true);
        } else
            dma_link(&R->out[1], src, bytes, true);
        fifo_chain(R->in, R->fifo_head, total);
        R->fifo_head = (R->fifo_head + total) % fifo_size;
        R->store_bytes = total;
        R->dma = DMA_STORE;
        dma_go();
        R->frames++;
        R->kept += samples;
    }
    R->staged = false;
    next_frame();
}

/* Where block j of the half in process was received: 0 or B_TWO, with B_VOID while the synthesizer settled. */
static unsigned place(unsigned j) {
    const uint64_t first = R->p_index + j * BLK;
    for (unsigned k = R->hops; k && k + HOPS > R->hops; k--) { /* hop k, from 1: odd ones go to the second frequency */
        const uint64_t at = R->hop_at[(k - 1) % HOPS];
        if (at < first + BLK) return (k & 1 ? B_TWO : 0) | (at + R->cfg.settle > first ? B_VOID : 0);
    }
    return 0;
}

/* A packet began at `start`. The hop is due `longest` later, and from then on every `period`, by the clock: a half is
 * processed up to 2 ms after its samples came, which is too late to wait for each packet's end. */
static void heard(uint64_t start) {
    const uint64_t due = start + R->cfg.longest;
    const int32_t period = R->cfg.period;
    if (R->locked) {
        int32_t off = (int32_t)(due - R->next_hop) % period;
        if (off > period / 2) off -= period;
        if (off < -period / 2) off += period;
        if (off > period / 16 || off < -period / 16) return; /* something else */
        R->next_hop += off;
    } else {
        R->next_hop = due; /* at once if that is over */
        R->locked = true;
    }
    R->misses = 0;
}

/* Watch for packets, block by block. One that ends in PAD quiet blocks is over. */
static void follow(unsigned j) {
    const unsigned h = R->hot[j];
    const uint64_t index = R->p_index + j * BLK;
    if (h & B_VOID) {
        R->start = 0;
        R->cut = true;
        R->still = 0;
    } else if (!(h & B_HOT)) {
        if (++R->still >= PAD) R->start = 0, R->cut = false;
    } else {
        R->still = 0;
        if (!R->start) R->start = index + 1, R->told = R->cut; /* + 1: 0 means none */
        if (!R->told && index + BLK - (R->start - 1) >= R->cfg.packet) {
            R->told = true;
            heard(R->start - 1);
        }
    }
}

/* Hop if it is time. `now`: number of the sample being written; `room`: samples left until the bank switch. */
static void hop_poll(uint64_t now, unsigned room) {
    if (!R->locked || now < R->next_hop || room < R->cfg.hz / 10000) return;
    if (R->cfg.packet && ++R->misses > MISSES) { /* lost it: stay here until a packet comes by */
        R->locked = false;
        return;
    }
    const uint32_t c = esp_cpu_get_cycle_count();
    R->hop_at[R->hops++ % HOPS] = now;
    R->two ^= 1;
    lo_hop_to(&R->lo[R->two]);
    R->next_hop += R->cfg.period;
    const uint32_t spent = esp_cpu_get_cycle_count() - c;
    if (spent > R->hop_max) R->hop_max = spent;
}

/* n samples at p are ready to be looked at, and there is room for STASH words before them. */
static void take(uint32_t *p, unsigned n) {
    p -= R->stash_n;
    memcpy(p, R->stash, R->stash_n * 4);
    unsigned total = n + R->stash_n;
    R->p = p;
    R->packed = (uint8_t *)((uintptr_t)p & ~31u);
    R->p_index = R->index - R->stash_n;
    R->index += n;
    R->blks = total / BLK;
    R->decide = R->blks - PAD; /* the last blocks wait for what follows them */
    R->stash_n = total - R->decide * BLK;
    memcpy(R->stash, p + R->decide * BLK, R->stash_n * 4);
    R->at = 0;
    R->state = ST_POWER;
}

/* One short piece of work on the finished half: never more than about 2500 cycles. */
static void work(void) {
    switch (R->state) {
    case ST_DECIMATE:
        decimate_piece(&R->dec, R->raw + R->raw_at, R->raw + (R->raw_at >> R->cfg.stages), R->cfg.stages);
        R->raw_at += DECIMATE_PIECE;
        if (R->raw_at == R->raw_n) take(R->raw, R->raw_n >> R->cfg.stages);
        break;
    case ST_POWER: {
        unsigned end = R->at + 4 < R->blks ? R->at + 4 : R->blks;
        /* All blocks of this piece from one frequency, or one at a time around a hop. */
        while (R->at < end) {
            const unsigned where = place(R->at), f = where & B_TWO ? 1 : 0, step = power_step[R->cfg.rate], stop = R->cfg.mhz2 ? R->at + 1 : end;
            const uint32_t threshold = R->cfg.threshold[f];
            const int dc_i = R->cfg.dc_i[f], dc_q = R->cfg.dc_q[f];
            const scale_t *scale = R->scale[f];
            const unsigned by = R->cfg.rate < 5 ? 2 : 1; /* only 4 MS/s leaves time for the steps in between */
            unsigned at = R->at;
            if (where & B_VOID) {
                R->hot[at++] = where;
            } else if (R->cfg.bits == 4) {
                for (; at < stop; at++) {
                    uint32_t peak, power = block_level(R->p + at * BLK, step, dc_i, dc_q, &peak);
                    unsigned k = 0;
                    while (peak > scale[k].limit) k += by;
                    R->hot[at] = where | k << 2 | (!threshold || power > threshold ? B_HOT : 0);
                }
            } else for (; at < stop; at++)
                R->hot[at] = where | (!threshold || block_power(R->p + at * BLK, step, dc_i, dc_q) > threshold ? B_HOT : 0);
            R->at = at;
        }
        if (R->at == R->blks) R->state = ST_SELECT;
        break;
    }
    case ST_SELECT: { /* bit 1 = keep: hot, or within PAD blocks of one */
        for (unsigned j = 0; j < R->decide; j++) {
            bool near = false;
            for (unsigned k = 0; k <= PAD; k++) near |= R->hot[j + k] & B_HOT;
            if (R->cfg.packet) follow(j);
            if (R->hot[j] & B_HOT) {
                R->hang = PAD + 1;
            }
            if (R->hang) {
                near = true;
                R->hang--;
            }
            if (R->cfg.burst) { /* a burst ends with PAD quiet blocks */
                if (R->hot[j] & B_HOT) {
                    R->run++;
                    R->quiet = 0;
                } else if (++R->quiet >= PAD)
                    R->run = 0;
                if (R->run > R->cfg.burst) {
                    near = false;
                    R->hang = 0; /* nothing of its end either */
                }
            }
            if (near && !(R->hot[j] & B_VOID)) R->hot[j] |= B_KEEP;
        }
        R->at = 0;
        R->state = ST_PACK;
        next_frame();
        break;
    }
    case ST_PACK:
        if (R->staged) {
            if (R->dma == DMA_IDLE) store_frame();
            break;
        }
        for (unsigned k = 0; k < 4 && R->f_done < R->f_blks; k++, R->f_done++) {
            unsigned b = R->f_first + R->f_done;
            if (R->cfg.bits == 4)
                R->f_sum += block_pack4(R->p + b * BLK, (uint32_t *)(R->packed + b * BLK), &R->scale[R->hot[b] & B_TWO ? 1 : 0][B_SCALE(R->hot[b])]);
            else
                R->f_sum += block_pack(R->p + b * BLK, (uint32_t *)(R->packed + b * BLK * 2));
        }
        if (R->f_done == R->f_blks) R->staged = true;
        break;
    default: break;
    }
}

/* ---- ring ---- */

static inline uint32_t *bank(unsigned b) { return (uint32_t *)(b ? BANK_B : BANK_A); }
static inline unsigned write_index(void) { return REG_READ(DUMP_MODE) & RING_MASK; }

IRAM_ATTR __attribute__((noinline)) static void lend(uint32_t saved, unsigned blocks) {
    REG_WRITE(OWNER, (saved & ~OWNER_MASK) | (blocks << 9));
    __asm__ volatile("fence rw, rw" ::: "memory");
    (void)REG_READ(OWNER);
}

IRAM_ATTR __attribute__((noinline)) static void sentinels(unsigned b, unsigned at) {
    uint32_t *p = bank(b) + (at & RING_MASK); /* neither window crosses the ring's end */
    for (unsigned j = 0; j < GUARD; j += 4, p += 4) p[0] = p[1] = p[2] = p[3] = SENTINEL;
}

/* First word after `at` that is (or is not) a sentinel; GUARD if there is none. */
IRAM_ATTR __attribute__((noinline)) static unsigned edge(unsigned b, unsigned at, bool want_sentinel) {
    const uint32_t *p = bank(b) + (at & RING_MASK);
    unsigned lo = 0, hi = GUARD;
    while (lo < hi) {
        unsigned mid = (lo + hi) / 2;
        if ((p[mid] == SENTINEL) == want_sentinel)
            hi = mid;
        else
            lo = mid + 1;
    }
    return lo;
}

static void feed_watchdogs(void) { /* interrupts are masked: nobody else does it */
    timg_dev_t *const t[] = {&TIMERG0, &TIMERG1};
    for (unsigned j = 0; j < 2; j++) {
        t[j]->wdtwprotect.val = 0x50D83AA1;
        t[j]->wdtfeed.val = 1;
        t[j]->wdtwprotect.val = 0;
    }
}

static void prepare_bank(unsigned b) {
    unsigned start = b ? TARGET_B : TARGET_A;
    sentinels(b, start);
    sentinels(b, start + HALF);
}

/* Bank b came back holding ring samples [first, first + n): queue it for processing. */
static void accept(unsigned b, unsigned first, unsigned n) {
    uint32_t *p = bank(b);
    if (!b && first + n > RING) /* A's wrapped tail: append it (the engine leaves A's upper 64 KiB alone) */
        memcpy(p + RING, p, (first + n - RING) * 4);
    p += first;
    if (!R->cfg.stages) {
        take(p, n);
        return;
    }
    p -= R->carry_n; /* B's half starts 256 words in: room for this and for take() */
    memcpy(p, R->carry, R->carry_n * 4);
    n += R->carry_n;
    R->raw = p;
    R->raw_n = n & ~(DECIMATE_PIECE - 1);
    R->raw_at = 0;
    R->carry_n = n - R->raw_n;
    memcpy(R->carry, p + R->raw_n, R->carry_n * 4);
    R->state = ST_DECIMATE;
}

static void fail(uint32_t code, uint32_t detail) {
    R->fail = code;
    R->detail = detail;
}

static void run(void) {
    const uint32_t saved = REG_READ(OWNER);
    const unsigned cycles_per_sample = CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ * 1000000u / (R->cfg.hz << R->cfg.stages);
    unsigned irq = portSET_INTERRUPT_MASK_FROM_ISR();
    prepare_bank(0);
    prepare_bank(1);
    REG_WRITE(DUMP_CTRL, 0);
    REG_WRITE(DUMP_WRITER, 0);
    REG_WRITE(0x600a9c04, 0xffffffffu); /* dump clocks and source gate, as the stock adctrig() sets them */
    REG_SET_BIT(0x600a0800, 4);
    REG_CLR_BIT(0x600a20b4, 1);
    REG_WRITE(DUMP_PACK, (REG_READ(DUMP_PACK) & ~0x01ffffffu) | 24u | (25u << 6) | (26u << 12) | (27u << 18) | BIT(24));
    REG_WRITE(DUMP_MODE, (REG_READ(DUMP_MODE) & ~0x00fe0000u) | (15u << 17) | ((R->cfg.stages ? 5 : R->cfg.rate) << 21));
    REG_WRITE(DUMP_CTRL, CTRL_RING | BIT(18));
    REG_WRITE(DUMP_CTRL, CTRL_RING);
    lend(saved, 1); /* bank A */
    int64_t t0 = esp_timer_get_time();
    REG_WRITE(DUMP_CTRL, CTRL_RING | BIT(31));

    unsigned cur = 0, start = TARGET_A, expected = GUARD; /* GUARD: not known yet */
    bool starting = true, other_ready = true;
    /* The first half only starts the ring: wait for A's nominal start, and take samples from B's first one on. */
    while (write_index() < TARGET_A)
        if (esp_timer_get_time() - t0 > 20000) {
            fail(FAIL_LATE, write_index());
            goto stop;
        }
    for (;;) {
        const uint32_t half_start = esp_cpu_get_cycle_count();
        /* Until the switch point: work in short pieces, output, and the bank's next turn. */
        unsigned done;
        for (;;) {
            done = (write_index() - start) & RING_MASK;
            if (done >= HALF) break;
            uint32_t c0 = esp_cpu_get_cycle_count();
            R->cycles_left = (int32_t)((HALF - done) * cycles_per_sample) - PREPARE_CYCLES;
            dma_poll();
            if (R->cfg.mhz2 && expected != GUARD) hop_poll(R->index + done - expected, HALF - done);
            if (c0 - half_start > 4 * HALF * cycles_per_sample) { /* the engine stands still */
                fail(FAIL_STALL, done);
                goto stop;
            }
            const unsigned state = R->state;
            if (!other_ready) {
                if (R->state == ST_READY && R->dma != DMA_STORE) {
                    prepare_bank(!cur);
                    other_ready = true;
                    R->state = ST_IDLE;
                } else if (R->cycles_left <= 0) { /* out of time: give up the rest of this half */
                    give_up();
                } else
                    work();
            }
            uint32_t c1 = esp_cpu_get_cycle_count();
            out_poll();
            uint32_t spent = esp_cpu_get_cycle_count() - c0;
            if (!other_ready) {
                R->cycles[state == ST_DECIMATE ? ST_POWER : state < 4 ? state : 0] += c1 - c0;
                R->cycles[4] += spent - (c1 - c0);
            }
            if (spent > R->slice_max) R->slice_max = spent;
        }
        unsigned late = done - HALF;
        if (late > R->late_max) R->late_max = late;
        if (late > LATE_LIMIT || !other_ready) {
            fail(FAIL_LATE, late | (other_ready ? 0 : 0x10000));
            if (cur && start + done > BANK_B_WORDS - 256u) R->heap_hit = true;
            break;
        }
        lend(saved, cur ? 1 : 2);
        for (uint32_t t = esp_cpu_get_cycle_count(); esp_cpu_get_cycle_count() - t < 16 * cycles_per_sample;) {}
        if (starting) { /* A's first pass overwrote its sentinels and only served to start the ring */
            prepare_bank(cur);
            starting = false;
        } else {
            unsigned head = edge(cur, start, false), tail = edge(cur, start + HALF, true);
            if (tail == GUARD) {
                fail(FAIL_END, late);
                break;
            }
            if (head == GUARD || (expected != GUARD && head != expected)) {
                fail(FAIL_START, head | (expected << 16));
                break;
            }
            accept(cur, start + head, HALF + tail - head);
            other_ready = false;
            expected = tail; /* where the next half must begin */
            R->units++;
        }
        start = cur ? TARGET_A : TARGET_B;
        cur = !cur;
        feed_watchdogs();
        if (R->cfg.want && R->index - R->stash_n >= R->cfg.want) break;
        if (usb_serial_jtag_ll_rxfifo_data_available()) {
            R->by_host = true;
            break;
        }
        if (R->fifo_used && esp_timer_get_time() - R->progress > 3000000) {
            fail(FAIL_HOST, 0);
            break;
        }
    }
stop:
    REG_WRITE(DUMP_CTRL, 0);
    if (R->two) lo_hop_to(&R->lo[0]);
    REG_WRITE(OWNER, saved);
    __asm__ volatile("fence rw, rw" ::: "memory");
    (void)REG_READ(OWNER);
    R->elapsed_us = esp_timer_get_time() - t0;
    portCLEAR_INTERRUPT_MASK_FROM_ISR(irq);
}

/* Finish the last half, then empty the FIFO. */
static void drain(void) {
    R->cycles_left = INT32_MAX;
    R->progress = esp_timer_get_time();
    int64_t yield_at = R->progress;
    while (R->state == ST_DECIMATE || R->state == ST_POWER || R->state == ST_SELECT || R->state == ST_PACK || R->dma != DMA_IDLE || R->fifo_used ||
           R->tx_len[0] || R->tx_len[1]) {
        if (R->state == ST_IDLE || R->state == ST_READY) R->flush_at = 0; /* nothing more will come to fill a block */
        dma_poll();
        work();
        out_poll();
        int64_t now = esp_timer_get_time();
        if (now - R->progress > 3000000) {
            if (!R->fail) fail(FAIL_HOST, 1);
            break;
        }
        if (now - yield_at > 100000) { /* let the idle task run now and then */
            vTaskDelay(1);
            yield_at = esp_timer_get_time();
        }
    }
    for (int64_t t0 = esp_timer_get_time(); R->dma != DMA_IDLE;) {
        dma_poll();
        if (esp_timer_get_time() - t0 > 100000) {
            fail(FAIL_DMA, R->dma);
            ahb_dma_ll_rx_reset_channel(&AHB_DMA, dma_ch);
            ahb_dma_ll_tx_reset_channel(&AHB_DMA, dma_ch);
            break;
        }
    }
}

static void recorder_task(void *arg) {
    (void)arg;
    run();
    drain();
    R->index -= R->stash_n; /* held back for the squelch and never sent: not part of the recording */
    xSemaphoreGive(finished);
    vTaskSuspend(NULL);
}

static int by_value(const void *a, const void *b) {
    uint32_t x = *(const uint32_t *)a, y = *(const uint32_t *)b;
    return (x > y) - (x < y);
}

/* Noise floor and DC offset from one snapshot. The floor is the 25th percentile of block powers, so bursts don't raise it. */
static bool measure(rec_config_t *c, unsigned f, float squelch_db, float *floor_dbfs) {
    const uint32_t *d;
    unsigned us;
    unsigned n = 16320;
    if (!hook->snapshot(n, c->stages ? 5 : c->rate, &d, &us)) return false; /* it has replied */
    if (c->stages) {
        decimate_t *dec = spectrum_scratch().p; /* the recording's own state isn't there yet */
        decimate_start(dec);
        for (unsigned j = 0; j < n; j += DECIMATE_PIECE) decimate_piece(dec, d + j, (uint32_t *)d + (j >> c->stages), c->stages);
        n >>= c->stages;
        d += DECIMATE_PIECE; /* the filters' start */
        n = (n - DECIMATE_PIECE) & ~(BLK - 1);
    }
    const unsigned blocks = n / BLK, step = power_step[c->rate];
    int64_t si = 0, sq = 0;
    for (unsigned j = 0; j < n; j++) {
        si += (int32_t)(d[j] << 22) >> 22;
        sq += (int32_t)(d[j] << 12) >> 22;
    }
    const int dc_i = (int)lrintf((float)si / n);
    const int dc_q = (int)lrintf((float)sq / n);
    c->dc_i[f] = dc_i;
    c->dc_q[f] = dc_q;
    uint32_t *power = (uint32_t *)d; /* in place: block j's result lands in words already read */
    for (unsigned j = 0; j < blocks; j++) power[j] = block_power(d + j * BLK, step, dc_i, dc_q);
    qsort(power, blocks, sizeof(*power), by_value);
    float floor = power[blocks / 4] ? power[blocks / 4] : 1;
    *floor_dbfs = 10 * log10f(floor / (BLK / step) / (512.0f * 512.0f));
    float t = squelch_db > 0 ? floor * powf(10, squelch_db / 10) : 0;
    c->threshold[f] = t > 4e9f ? 4000000000u : t > 0 && t < 1 ? 1 : (uint32_t)t;
    return true;
}

static const unsigned rates[] = {80000000, 40000000, 20000000, 10000000, 8000000, 4000000, 2000000, 1000000};

typedef struct { unsigned mhz, period_us, packet_us, longest_us, settle_us; } second_t;

static void record(unsigned ms, unsigned rate, float squelch_db, unsigned bits, unsigned burst_us, unsigned link, const second_t *two) {
    static const char *const names[] = {"ok", "late", "start", "end", "host", "stall", "dma"};
    rec_config_t c = {.rate = rate, .hz = rates[rate], .stages = rate > 5 ? rate - 5 : 0, .bits = bits, .link = link, .want = (uint64_t)ms * (rates[rate] / 1000)};
    if (burst_us) c.burst = (burst_us * (rates[rate] / 1000000) + BLK - 1) / BLK;
    float floor_dbfs[2] = {0};
    lo_hop_t lo[2] = {0};
    if (two->mhz) {
        const float per_us = c.hz / 1e6f;
        c.mhz2 = two->mhz;
        c.period = lrintf(two->period_us * per_us);
        c.packet = lrintf(two->packet_us * per_us);
        c.longest = lrintf(two->longest_us * per_us);
        c.settle = lrintf(two->settle_us * per_us);
        hook->learn(two->mhz, lo);
        lo_hop_to(&lo[1]); /* measured as the recording will have it, not as the PHY would set it up */
        esp_rom_delay_us(300);
        const bool ok = measure(&c, 1, squelch_db, &floor_dbfs[1]);
        lo_hop_to(&lo[0]);
        esp_rom_delay_us(300);
        if (!ok) return;
    }
    if (!measure(&c, 0, squelch_db, &floor_dbfs[0])) return;
    spectrum_scratch_t s = spectrum_scratch();
    if (s.size < sizeof(rec_t)) {
        reply("ERR rec_memory\n");
        return;
    }
    R = s.p;
    memset(R, 0, sizeof(*R));
    spectrum_forget();
    R->cfg = c;
    for (unsigned f = 0; f < 2; f++) make_scales(R->scale[f], c.dc_i[f], c.dc_q[f]);
    memcpy(R->lo, lo, sizeof(lo));
    decimate_start(&R->dec);
    if (two->mhz && !c.packet) R->locked = true, R->next_hop = c.period;
    R->progress = esp_timer_get_time();
    unsigned saved[2];
    if (link) spi_link_open(&R->link, spi_block, link == 2, false); /* before the reply: the host then watches the ready line */
    hook->prepare(saved);
    char h[560], second[120] = "";
    if (two->mhz) snprintf(second, sizeof(second), ",\"mhz2\":%u,\"floor2_dbfs\":%.1f,\"dc2\":[%d,%d]", two->mhz, floor_dbfs[1], c.dc_i[1], c.dc_q[1]);
    snprintf(h, sizeof(h), "REC {\"mhz\":%u,\"hz\":%u,\"ms\":%u,\"squelch_db\":%.1f,\"floor_dbfs\":%.1f,\"dc\":[%d,%d],\"bits\":%u,\"burst_us\":%u,\"spi\":%u,\"fifo\":%" PRIu32 "%s}\n",
             hook->frequency_mhz(), c.hz, ms, squelch_db, floor_dbfs[0], c.dc_i[0], c.dc_q[0], bits, burst_us, link ? spi_block : 0, fifo_size, second);
    reply(h);
    for (int64_t t0 = esp_timer_get_time(); !usb_serial_jtag_ll_txfifo_writable();)
        if (esp_timer_get_time() - t0 > 1000000) { /* the host is gone: nobody to record for */
            if (link) spi_link_close(&R->link);
            hook->restore(saved);
            return;
        }
    TaskHandle_t t = xTaskCreateStatic(recorder_task, "rec", sizeof(R->stack) / sizeof(StackType_t), NULL,
                                       uxTaskPriorityGet(NULL) + 1, R->stack, &R->tcb);
    xSemaphoreTake(finished, portMAX_DELAY);
    unsigned stack_left = uxTaskGetStackHighWaterMark(t);
    vTaskDelete(t);
    vTaskDelay(2); /* the idle task lets go of the static TCB */
    const unsigned blocks = link ? R->link.seq : 0, cut = link ? R->link.cut : 0, starved = link ? R->link.starved : 0;
    if (link) spi_link_close(&R->link);
    hook->restore(saved);
    bool heap_ok = !R->heap_hit && heap_caps_check_integrity_all(false);
    while (burst_serial_stop_requested()) {}
    snprintf(h, sizeof(h),
             "RECEND {\"status\":\"%s\",\"detail\":%" PRIu32 ",\"halves\":%" PRIu32 ",\"samples\":%" PRIu64 ",\"us\":%" PRIu64
             ",\"kept\":%" PRIu64 ",\"lost\":%" PRIu32 ",\"unfinished\":%" PRIu32 ",\"frames\":%" PRIu32 ",\"seq\":%" PRIu32
             ",\"late_max\":%" PRIu32 ",\"slice_max\":%" PRIu32 ",\"fifo_max\":%" PRIu32 ",\"by_host\":%d,\"heap_ok\":%d,\"stack\":%u,\"dma_retries\":%u,"
             "\"hops\":%u,\"hop_max\":%u,\"spi_blocks\":%u,\"spi_cut\":%u,\"spi_starved\":%u,"
             "\"kcycles\":[%" PRIu64 ",%" PRIu64 ",%" PRIu64 ",%" PRIu64 ",%" PRIu64 "]}\n",
             names[R->fail], R->detail, R->units, R->index, R->elapsed_us, R->kept, R->lost, R->unfinished, R->frames, R->seq,
             R->late_max, R->slice_max, R->fifo_max, R->by_host, heap_ok, stack_left, R->dma_retries, R->hops, R->hop_max, blocks, cut, starved, R->cycles[0] / 1000, R->cycles[1] / 1000,
             R->cycles[2] / 1000, R->cycles[3] / 1000, R->cycles[4] / 1000);
    reply(h);
    if (!heap_ok) {
        vTaskDelay(pdMS_TO_TICKS(50));
        esp_restart();
    }
}

/* USBTEST <KiB> <mode>: how fast the USB port really is. Mode 0: burst_serial_send(). 1: the LL write call, no
 * flush after full packets (the hardware sends those by itself). 2: as 1, with plain register writes. */
static void usb_test(unsigned kib, unsigned mode) {
    char h[96];
    uint8_t *b = heap_caps_malloc(1024, MALLOC_CAP_INTERNAL);
    if (!b) {
        reply("ERR rec_memory\n");
        return;
    }
    for (unsigned j = 0; j < 1024; j++) b[j] = j * 7 + (j >> 8);
    snprintf(h, sizeof(h), "USBTEST %u %u\n", kib * 1024, mode);
    reply(h);
    int64_t t0 = esp_timer_get_time(), last = t0;
    for (unsigned k = 0; k < kib; k++) {
        if (!mode) {
            if (!burst_serial_send(b, 1024)) break;
            continue;
        }
        for (unsigned at = 0; at < 1024;) {
            int64_t now = esp_timer_get_time();
            if (!usb_serial_jtag_ll_txfifo_writable()) {
                if (now - last > 3000000) goto out;
                continue;
            }
            last = now;
            if (mode == 1)
                at += usb_serial_jtag_ll_write_txfifo(b + at, 64);
            else
                for (unsigned end = at + 64; at < end; at++) USB_SERIAL_JTAG.ep1.val = b[at];
        }
        if (!(k & 63)) vTaskDelay(1);
    }
out:
    snprintf(h, sizeof(h), "USBTESTEND %lld\n", (long long)(esp_timer_get_time() - t0));
    free(b);
    for (t0 = esp_timer_get_time(); !usb_serial_jtag_ll_txfifo_writable() && esp_timer_get_time() - t0 < 1000000;) {}
    reply(h);
}

/* SPITEST <KiB> <mode>: the SPI link without the radio. Mode 1: normal, 2: early data, 3: the chip reads itself back on
 * three unwired pins, which checks everything but the wires and the clock. The data is a ring of 32-bit words, word k being
 * k * 2654435761; its length is no multiple of a block's payload, so blocks also cross the ring's end. */
static void spi_test(unsigned kib, unsigned mode) {
    const uint32_t ring = fifo_size < 256 * 1024 ? fifo_size & ~63u : 200 * 1024;
    const bool cached = esp_ptr_external_ram(fifo);
    char h[200];
    spi_link_t *l = heap_caps_aligned_calloc(32, 1, sizeof(*l), MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA);
    uint8_t *back = mode == 3 ? heap_caps_malloc(spi_block, cached ? MALLOC_CAP_SPIRAM : MALLOC_CAP_INTERNAL) : NULL;
    if (mode == 3 && !back && cached) back = fifo + ring; /* the FIFO takes all of the PSRAM, and is idle now */
    if (!l || (mode == 3 && !back)) {
        free(l);
        reply("ERR rec_memory\n");
        return;
    }
    spectrum_forget();
    for (uint32_t k = 0; k < ring / 4; k++) ((uint32_t *)fifo)[k] = k * 2654435761u;
    if (cached) esp_cache_msync(fifo, ring, ESP_CACHE_MSYNC_FLAG_DIR_C2M | ESP_CACHE_MSYNC_FLAG_UNALIGNED);
    spi_link_open(l, spi_block, mode == 2, mode == 3);
    snprintf(h, sizeof(h), "SPITEST {\"kib\":%u,\"mode\":%u,\"spi\":%u,\"ring\":%" PRIu32 "}\n", kib, mode, spi_block, ring);
    reply(h);
    int64_t t0 = esp_timer_get_time(), last = t0, yield_at = t0;
    uint32_t left = kib * 1024, at = 0, wrong = 0;
    bool timeout = false;
    while (left) {
        const int64_t now = esp_timer_get_time();
        const int state = spi_link_poll(l);
        if (state == SPI_LINK_SENT) {
            left -= l->bytes;
            at = (at + l->bytes) % ring;
            last = now;
        }
        if (!l->armed && left) {
            const uint32_t n = left > spi_block - SPI_LINK_HEADER ? spi_block - SPI_LINK_HEADER : left;
            spi_link_arm(l, fifo, ring, at, n);
            if (mode == 3) {
                spi_link_clock_self(back, spi_block);
                if (memcmp(back, &l->h, sizeof(l->h))) wrong++;
                for (uint32_t k = 0; k < n; k++) wrong += back[sizeof(l->h) + k] != fifo[(at + k) % ring];
            }
        }
        if (now - last > 3000000) {
            timeout = true;
            break;
        }
        if (now - yield_at > 100000) {
            vTaskDelay(1);
            yield_at = esp_timer_get_time();
        }
        if (usb_serial_jtag_ll_rxfifo_data_available()) break;
    }
    snprintf(h, sizeof(h), "SPITESTEND {\"us\":%lld,\"blocks\":%" PRIu32 ",\"cut\":%" PRIu32 ",\"starved\":%" PRIu32 ",\"wrong\":%" PRIu32 ",\"timeout\":%d}\n",
             (long long)(esp_timer_get_time() - t0), l->seq, l->cut, l->starved, wrong, timeout);
    spi_link_close(l);
    if (mode == 3) {
        if (back != fifo + ring) free(back);
        else esp_cache_msync(back, spi_block, ESP_CACHE_MSYNC_FLAG_DIR_C2M | ESP_CACHE_MSYNC_FLAG_UNALIGNED); /* no late write-back into a recording */
    }
    free(l);
    reply(h);
}

bool recorder_command(const char *line) {
    unsigned ms, rate, tenths = 0, bits = 8, burst_us = 0, link = 0;
    second_t two = {0};
    char extra;
    if (!strcmp(line, "MEM?")) {
        char h[160];
#if CONFIG_SPIRAM
        const unsigned psram = esp_psram_get_size();
#else
        const unsigned psram = 0;
#endif
        snprintf(h, sizeof(h), "MEM {\"internal\":%u,\"largest\":%u,\"lowest\":%u,\"psram\":%u,\"fifo\":%" PRIu32 "}\n",
                 (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL), (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL),
                 (unsigned)heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL), psram, fifo_size);
        reply(h);
        return true;
    }
    if (sscanf(line, "USBTEST %u %u %c", &ms, &rate, &extra) == 2 && ms && ms <= 65536 && rate < 3) {
        if (burst_serial_port() == BURST_SERIAL_UART) reply("ERR rec_transport\n");
        else usb_test(ms, rate);
        return true;
    }
    if (sscanf(line, "SPITEST %u %u %c", &ms, &rate, &extra) == 2 && ms && ms <= 1048576 && rate && rate <= 3) {
        if (!fifo || !spi_link_available()) reply("ERR rec_no_spi\n");
        else spi_test(ms, rate);
        return true;
    }
    if (strncmp(line, "REC ", 4)) return false;
    int f = sscanf(line, "REC %u %u %u %u %u %u %u %u %u %u %u %c", &ms, &rate, &tenths, &bits, &burst_us, &link, &two.mhz, &two.period_us,
                   &two.packet_us, &two.longest_us, &two.settle_us, &extra);
    if (f == 11 && (two.mhz < 5150 || two.mhz > 5900 || hook->frequency_mhz() < 5150 || rate < 4 || rate > 5 || two.period_us < 2500 || two.period_us > 100000 ||
                    two.settle_us > 2000 || two.longest_us >= two.period_us || two.packet_us > two.longest_us || (two.packet_us && !tenths))) reply("ERR rec_hop\n");
    else if (f < 2 || (f > 6 && f != 11) || link > 2 || rate < 2 || rate > 7 || /* 40 MS/s leaves no time to store anything */ ms > 3600000 || tenths > 400 || burst_us > 1000000 || (burst_us && !tenths) ||
        (bits != 8 && (bits != 4 || rate < 3)) /* 4 bits take too long at 20 MS/s */) reply("ERR rec_args\n");
    else if (!fifo) reply("ERR rec_memory\n");
    else if (burst_serial_port() == BURST_SERIAL_UART) reply("ERR rec_transport\n");
    else if (link && !spi_link_available()) reply("ERR rec_no_spi\n");
    else record(ms, rate, tenths / 10.0f, bits, burst_us, link, &two);
    return true;
}

void recorder_reserve(void) {
    if (heap_caps_get_total_size(MALLOC_CAP_SPIRAM) >= 65536 && LOW_END - (uintptr_t)&_heap_start >= 1024)
        heap_caps_add_region((intptr_t)&_heap_start, LOW_END);
}

void recorder_init(const recorder_hooks_t *hooks) {
    hook = hooks;
    size_t size = heap_caps_get_largest_free_block(MALLOC_CAP_SPIRAM);
    const bool psram = size >= 65536;
    gdma_channel_alloc_config_t cfg = {0};
    if (gdma_new_ahb_channel(&cfg, &dma_tx, &dma_rx) != ESP_OK) return;
    gdma_trigger_t trig = GDMA_MAKE_TRIGGER(GDMA_TRIG_PERIPH_M2M, 0);
    uint32_t ids = 0;
    if (gdma_get_free_m2m_trig_id_mask(dma_tx, &ids) != ESP_OK || !ids) return;
    trig.instance_id = __builtin_ctz(ids);
    gdma_transfer_config_t transfer = {.max_data_burst_size = 32, .access_ext_mem = true};
    gdma_strategy_config_t strategy = {0};
    finished = xSemaphoreCreateBinary();
    if (gdma_connect(dma_tx, trig) != ESP_OK || gdma_connect(dma_rx, trig) != ESP_OK ||
        gdma_config_transfer(dma_tx, &transfer) != ESP_OK || gdma_config_transfer(dma_rx, &transfer) != ESP_OK ||
        gdma_apply_strategy(dma_tx, &strategy) != ESP_OK || gdma_apply_strategy(dma_rx, &strategy) != ESP_OK ||
        gdma_get_group_channel_id(dma_tx, NULL, &dma_ch) != ESP_OK || !finished)
        return;
    if (psram) {
        size = (size - 256) & ~31u;
        fifo = heap_caps_aligned_alloc(32, size, MALLOC_CAP_SPIRAM);
    } else {
        const uintptr_t from = ((uintptr_t)&_heap_start + 31) & ~31u;
        size = from < LOW_END ? LOW_END - from : 0;
        if (size >= FIFO_LEAST) fifo = (uint8_t *)from;
    }
    if (!fifo) return;
    fifo_size = size;
    spi_block = size < 4 * SPI_LINK_BLOCK ? SPI_LINK_SMALL : SPI_LINK_BLOCK;
    spi_link_init();
}
