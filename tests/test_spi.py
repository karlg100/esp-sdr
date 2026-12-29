"""Compile the production SPI output against a mocked IDF slave driver, for every target."""
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest

from test_gpio import TARGETS

ROOT = Path(__file__).resolve().parents[1]
HEADERS = {
    'sdkconfig.h': '',
    'driver/gpio.h': '''#include <stdint.h>
#define GPIO_MODE_OUTPUT 2
#define GPIO_PULLUP_ONLY 0
int gpio_set_level(int, unsigned);
int gpio_set_direction(int, int);
int gpio_set_pull_mode(int, int);
''',
    'freertos/FreeRTOS.h': '#define pdMS_TO_TICKS(x) (x)\n',
    'driver/spi_slave.h': '''#include <stddef.h>
#include <stdint.h>
#define ESP_OK 0
#define SPI2_HOST 1
#define SPI3_HOST 2
#define SPI_DMA_CH_AUTO 3
typedef struct { size_t length, trans_len; const void *tx_buffer; } spi_slave_transaction_t;
typedef struct { int mosi_io_num, miso_io_num, sclk_io_num, quadwp_io_num, quadhd_io_num, max_transfer_sz; } spi_bus_config_t;
typedef struct { int mode, spics_io_num, queue_size; void (*post_setup_cb)(spi_slave_transaction_t *), (*post_trans_cb)(spi_slave_transaction_t *); } spi_slave_interface_config_t;
int spi_slave_initialize(int, const spi_bus_config_t *, const spi_slave_interface_config_t *, int);
int spi_slave_free(int);
int spi_slave_queue_trans(int, spi_slave_transaction_t *, unsigned);
int spi_slave_get_trans_result(int, spi_slave_transaction_t **, unsigned);
''',
}
HARNESS = r'''
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "burst_gpio.h"
#include "burst_serial.h"
#include "burst_spi.h"
#include "driver/gpio.h"
#include "driver/spi_slave.h"

static char response[128];
static uint64_t taken;
static unsigned ready, rises, installs, frees, bytes, gone, cut;
static spi_slave_interface_config_t config;
static spi_slave_transaction_t *queued;
static uint8_t got[70000];

bool burst_serial_send(const void *p, size_t n) { memcpy(response, p, n); response[n] = 0; return true; }
void burst_gpio_take(uint64_t pins) { taken |= pins; }
int gpio_set_level(int pin, unsigned level) {
    assert(taken >> pin & 1);
    if (level && !ready) rises++;
    ready = level;
    return 0;
}
int gpio_set_direction(int pin, int mode) { (void)pin; (void)mode; return 0; }
int gpio_set_pull_mode(int pin, int mode) { (void)pin; (void)mode; return 0; }
int spi_slave_initialize(int host, const spi_bus_config_t *bus, const spi_slave_interface_config_t *slave, int dma) {
    (void)host; (void)dma;
    assert(taken == (1ull << bus->miso_io_num | 1ull << bus->sclk_io_num | 1ull << slave->spics_io_num | 1ull << PIN_READY));
    assert(bus->max_transfer_sz * 8 < 1 << 18); /* the shortest length register */
    config = *slave;
    installs++;
    return 0;
}
int spi_slave_free(int host) { (void)host; frees++; return 0; }
int spi_slave_queue_trans(int host, spi_slave_transaction_t *t, unsigned wait) {
    (void)host; (void)wait;
    assert(t->length % 32 == 0);
    queued = t;
    config.post_setup_cb(t);
    return 0;
}
int spi_slave_get_trans_result(int host, spi_slave_transaction_t **t, unsigned wait) {
    (void)host; (void)wait;
    if (gone) return -1;
    assert(ready);
    memcpy(got + bytes, queued->tx_buffer, queued->length / 8);
    bytes += queued->length / 8;
    queued->trans_len = cut ? 8 : queued->length;
    config.post_trans_cb(queued);
    *t = queued;
    return 0;
}
int main(void) {
    static uint32_t data[70000 / 4];
    for (unsigned j = 0; j < 70000 / 4; j++) data[j] = j * 2654435761u;
    char line[64] = "SPI?";
    assert(burst_spi_command(line) && !taken && !installs); /* asking takes no pins */
    fputs(response, stdout);
    strcpy(line, "CAP16 256 0");
    assert(!burst_spi_command(line) && !burst_spi_active() && !strcmp(line, "CAP16 256 0") && !taken);
    strcpy(line, "SPI CAP16 256 0");
    assert(!burst_spi_command(line) && burst_spi_active() && !strcmp(line, "CAP16 256 0"));
    const unsigned sizes[] = {512, 640, 643, 16384, 16385, 32760, 65520};
    for (unsigned k = 0; k < sizeof(sizes) / sizeof(*sizes); k++) {
        bytes = rises = 0;
        assert(burst_spi_send(data, sizes[k]));
        assert(bytes == (sizes[k] + 3) / 4 * 4 && !memcmp(got, data, sizes[k]));
        assert(rises == (sizes[k] + BURST_SPI_BLOCK - 1) / BURST_SPI_BLOCK && !ready);
    }
    assert(installs == 1 && !frees);
    /* A host that is gone or lets go early ends the capture, and the next command starts afresh. */
    for (unsigned k = 0; k < 2; k++) {
        gone = !k;
        cut = k;
        assert(!burst_spi_send(data, 512) && frees == k + 1 && !ready);
        strcpy(line, "SPI CAP20 256 0");
        assert(!burst_spi_command(line) && installs == k + 2);
    }
    strcpy(line, "INFO");
    assert(!burst_spi_command(line) && !burst_spi_active());
    return 0;
}
'''


@unittest.skipUnless(shutil.which('cc'), 'Host C compiler unavailable')
class SpiOutput(unittest.TestCase):
    def test_blocks_and_pins_on_all_targets(self):
        import json
        import re
        source = (ROOT / 'main/common/burst_spi.c').read_text()
        with tempfile.TemporaryDirectory() as directory:
            tmp = Path(directory)
            for name, text in HEADERS.items():
                (tmp / name).parent.mkdir(parents=True, exist_ok=True)
                (tmp / name).write_text(text)
            (tmp / 'harness.c').write_text(HARNESS)
            for target, (count, usb, uart, excluded) in TARGETS.items():
                with self.subTest(target=target):
                    branch = source[re.search(rf'CONFIG_IDF_TARGET_{target}\b', source).end():]
                    ready = re.search(r'READY = (\d+)', branch)[1]
                    binary = tmp / 'spi-test'
                    subprocess.run(['cc', '-std=c11', '-Wall', '-Wextra', '-Werror', '-fsanitize=undefined',
                                    f'-DCONFIG_IDF_TARGET_{target}=1', f'-DPIN_READY={ready}', '-I' + str(tmp),
                                    '-I' + str(ROOT / 'main/common'), str(ROOT / 'main/common/burst_spi.c'),
                                    str(tmp / 'harness.c'), '-o', str(binary)], check=True)
                    answer = subprocess.run([str(binary)], check=True, capture_output=True, text=True).stdout
                    info = json.loads(answer.removeprefix('SPI '))
                    pins = {info[k] for k in ('clock', 'data', 'select', 'ready')}
                    self.assertEqual(len(pins), 4)
                    self.assertFalse(pins & (excluded | set(usb or ()) | set(uart)))
                    self.assertLess(max(pins), count)


if __name__ == '__main__':
    unittest.main()
