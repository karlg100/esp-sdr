#pragma once
/* Optional SPI slave output for capture payloads, the same on every chip. See docs/spi.md. */
#include <stdbool.h>
#include <stddef.h>

/* Bytes per SPI transaction. The last one of a payload can be shorter, rounded up to four bytes. */
#define BURST_SPI_BLOCK 16384u

/* Handles "SPI?" and strips the prefix of "SPI <command>", which routes that command's captures here. Every other
 * command clears the route. Returns true if the line was answered. */
bool burst_spi_command(char *line);
bool burst_spi_active(void);
/* Offer the payload block by block. False if the host does not fetch a block within a second. */
bool burst_spi_send(const void *data, size_t size);
