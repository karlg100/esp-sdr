#pragma once
#include <stdbool.h>
#include <stdint.h>

/* Initialize once after the radio and transports have claimed their pins. */
void burst_gpio_init(void);
/* Dispatch after the receiver's serial ownership check, between captures. */
bool burst_gpio_command(const char *line);
/* Give pins (a bit mask) to another driver for good. `GPIO` no longer lists or changes them. */
void burst_gpio_take(uint64_t pins);
