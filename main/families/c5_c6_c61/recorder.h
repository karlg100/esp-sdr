/* Gap-free I/Q recorder for the ESP32-C5 (REC, USBTEST, MEM?). Protocol: docs/recorder.md. */
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "lo_hop.h"

typedef struct {
    unsigned (*frequency_mhz)(void);
    void (*prepare)(unsigned saved[2]);        /* tune, gain, filters: as for a snapshot */
    void (*restore)(const unsigned saved[2]);
    /* One ordinary snapshot, for the noise floor and DC offset. */
    bool (*snapshot)(unsigned n, unsigned rate, const uint32_t **data, unsigned *elapsed);
    void (*learn)(unsigned mhz, lo_hop_t at[2]); /* settings for hops: [0] the current frequency, where it ends up again, [1] mhz */
} recorder_hooks_t;

/* Call first thing at boot: with PSRAM, the memory kept for the recorder goes to the heap. */
void recorder_reserve(void);
/* Call once at boot, after the Wi-Fi stack is up. The FIFO is as large as the PSRAM allows, or some 24 KiB of SRAM without any. */
void recorder_init(const recorder_hooks_t *hooks);
bool recorder_available(void);
bool recorder_command(const char *line);
