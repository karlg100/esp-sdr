/* The PHY's channel setup takes milliseconds: it also resets the receiver, recalibrates and waits. Between two frequencies of one
 * band only the synthesizer has to change. So the PHY tunes to each frequency once, its settings are read back, and a hop
 * writes them again in the PHY's own order: divider, start values for the search, search, sigma-delta modulator, 5 GHz clock path. */
#include "lo_hop.h"
#include "esp_cpu.h"
#include "sdkconfig.h"
#include "soc/soc.h"

#define PLL     0x63u
#define CLOCK5G 0x65u

extern unsigned phy_i2c_readReg(unsigned, unsigned, unsigned);

/* 0: control (bit 3 loads the divider, bit 0 starts the search); 2-5: divider; 7, 15, 21, 27: start values; 19: modulator (bit 1) */
static const uint8_t regs[] = {0, 2, 3, 4, 5, 7, 15, 21, 27, 19};
enum { CTRL, DIV, X7 = 5, X15, X21, X27, SDM };
_Static_assert(sizeof(regs) == sizeof(((lo_hop_t *)0)->pll), "one value a register");

void lo_hop_learn(lo_hop_t *t) {
    for (unsigned j = 0; j < sizeof(regs); j++) t->pll[j] = phy_i2c_readReg(PLL, 1, regs[j]);
    t->clock = phy_i2c_readReg(CLOCK5G, 1, 2);
}

#define PORT    0x600af804u /* the second I2C master serves both blocks */

/* As the PHY does it, without its lock and without the ROM, whose data is out of reach while the radio owns the memory. */
static void put(unsigned block, unsigned reg, unsigned value) {
    while (REG_READ(PORT) & BIT(25)) {}
    REG_WRITE(PORT, 0x05000000u | value << 16 | reg << 8 | block);
    while (REG_READ(PORT) & BIT(25)) {}
}

void lo_hop_to(const lo_hop_t *t) {
    const unsigned ctrl = t->pll[CTRL], sdm = t->pll[SDM];
    put(PLL, 0, ctrl & ~8u);
    for (unsigned j = 0; j < 4; j++) put(PLL, 2 + j, t->pll[DIV + j]);
    put(PLL, 0, ctrl | 8u);
    put(PLL, 21, t->pll[X21]);
    put(PLL, 7, t->pll[X7]);
    put(PLL, 27, t->pll[X27]);
    put(PLL, 15, t->pll[X15]);
    put(PLL, 0, (ctrl | 8u) & ~1u);
    put(PLL, 0, ctrl | 9u);
    put(PLL, 19, sdm & ~3u);
    for (uint32_t c = esp_cpu_get_cycle_count(); esp_cpu_get_cycle_count() - c < 5 * CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ;) {}
    put(PLL, 19, (sdm & ~3u) | 2u);
    put(CLOCK5G, 2, t->clock);
}
