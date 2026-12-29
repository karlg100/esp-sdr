/* Capture payloads over SPI. The chip is the slave: it raises the ready line when a block is loaded and the host clocks
 * it out. Commands and text replies stay on the serial port. The pins are taken by the first SPI command, not at boot. */
#include "burst_spi.h"
#include <stdio.h>
#include <string.h>
#include "burst_gpio.h"
#include "burst_serial.h"
#include "driver/gpio.h"
#include "driver/spi_slave.h"
#include "freertos/FreeRTOS.h"
#include "sdkconfig.h"

/* The only part that differs per chip. The clock and data pins are the controller's direct (IO_MUX) pins, which allow
 * the fastest clock, except on the C5, where common boards do not bring them out. */
#define HOST SPI2_HOST
#if CONFIG_IDF_TARGET_ESP32
#undef HOST
#define HOST SPI3_HOST /* SPI2's data pin is a strapping pin here. */
enum { CLOCK = 18, DATA = 19, SELECT = 5, READY = 4 };
#elif CONFIG_IDF_TARGET_ESP32C2 || CONFIG_IDF_TARGET_ESP32C3
enum { CLOCK = 6, DATA = 2, SELECT = 10, READY = 3 };
#elif CONFIG_IDF_TARGET_ESP32C5
enum { CLOCK = 8, DATA = 9, SELECT = 10, READY = 24 };
#elif CONFIG_IDF_TARGET_ESP32C6
enum { CLOCK = 6, DATA = 2, SELECT = 7, READY = 3 };
#elif CONFIG_IDF_TARGET_ESP32C61
enum { CLOCK = 6, DATA = 2, SELECT = 23, READY = 22 };
#elif CONFIG_IDF_TARGET_ESP32H2
enum { CLOCK = 4, DATA = 0, SELECT = 1, READY = 10 };
#elif CONFIG_IDF_TARGET_ESP32S2 || CONFIG_IDF_TARGET_ESP32S3
enum { CLOCK = 12, DATA = 13, SELECT = 10, READY = 9 };
#elif CONFIG_IDF_TARGET_ESP32S31
enum { CLOCK = 20, DATA = 22, SELECT = 23, READY = 21 };
#else
#error Define the SPI pins for this target
#endif

static bool active, running;

static void loaded(spi_slave_transaction_t *t) {
    (void)t;
    gpio_set_level(READY, 1);
}

static void fetched(spi_slave_transaction_t *t) {
    (void)t;
    gpio_set_level(READY, 0);
}

static bool start(void) {
    if (running) return true;
    burst_gpio_take(1ull << CLOCK | 1ull << DATA | 1ull << SELECT | 1ull << READY);
    const spi_bus_config_t bus = {
        .mosi_io_num = -1,
        .miso_io_num = DATA,
        .sclk_io_num = CLOCK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = BURST_SPI_BLOCK,
    };
    const spi_slave_interface_config_t slave = {
        .mode = 1, /* The original ESP32's DMA needs mode 1 or 3. */
        .spics_io_num = SELECT,
        .queue_size = 1,
        .post_setup_cb = loaded,
        .post_trans_cb = fetched,
    };
    gpio_set_level(READY, 0);
    gpio_set_direction(READY, GPIO_MODE_OUTPUT);
    running = spi_slave_initialize(HOST, &bus, &slave, SPI_DMA_CH_AUTO) == ESP_OK;
    if (running) gpio_set_pull_mode(SELECT, GPIO_PULLUP_ONLY);
    return running;
}

static void stop(void) {
    if (running) spi_slave_free(HOST);
    running = false;
    gpio_set_level(READY, 0);
}

static void reply(const char *s) {
    burst_serial_send(s, strlen(s));
}

bool burst_spi_command(char *line) {
    active = false;
    if (!strcmp(line, "SPI?")) {
        char answer[96];
        snprintf(answer, sizeof(answer),
                 "SPI {\"clock\":%d,\"data\":%d,\"select\":%d,\"ready\":%d,\"mode\":1,\"block\":%u}\n", CLOCK,
                 DATA, SELECT, READY, BURST_SPI_BLOCK);
        reply(answer);
        return true;
    }
    if (strncmp(line, "SPI ", 4)) return false;
    if (!start()) {
        reply("ERR spi\n");
        return true;
    }
    memmove(line, line + 4, strlen(line + 4) + 1);
    active = true;
    return false;
}

bool burst_spi_active(void) {
    return active;
}

bool burst_spi_send(const void *data, size_t size) {
    const uint8_t *p = data;
    while (size) {
        const size_t part = size > BURST_SPI_BLOCK ? BURST_SPI_BLOCK : size;
        const size_t clocked = (part + 3) & ~(size_t)3;
        spi_slave_transaction_t block = {.length = clocked * 8, .tx_buffer = p}, *done;
        if (spi_slave_queue_trans(HOST, &block, 0) != ESP_OK ||
            spi_slave_get_trans_result(HOST, &done, pdMS_TO_TICKS(1000)) != ESP_OK ||
            block.trans_len < clocked * 8) {
            stop(); /* Only a fresh start unloads a block that was not fetched. */
            return false;
        }
        p += part;
        size -= part;
    }
    return true;
}
