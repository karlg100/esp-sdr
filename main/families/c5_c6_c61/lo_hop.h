/* Fast retuning between two frequencies of the 5 GHz band (ESP32-C5), while the dump engine runs. How: lo_hop.c. */
#pragma once
#include <stdint.h>

typedef struct {
    uint8_t pll[10], clock; /* what the PHY left in the synthesizer's registers for one frequency */
} lo_hop_t;

/* After the PHY has tuned the ordinary way: remember its settings. */
void lo_hop_learn(lo_hop_t *t);
/* Go there. Interrupts masked; uses only registers and *t. */
void lo_hop_to(const lo_hop_t *t);
