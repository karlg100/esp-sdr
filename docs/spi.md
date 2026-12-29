# Captures over SPI

Every burst firmware can send capture payloads over SPI instead of the serial port. This is for hosts with an SPI master,
such as a Raspberry Pi, and helps most on chips whose only other way out is a UART. Commands and text replies stay on USB
or UART. Nothing changes unless a command asks for it: the SPI pins are left alone until the first `SPI` command.

| Command | Reply |
| --- | --- |
| `SPI?` | `SPI {"clock":6,"data":2,"select":10,"ready":3,"mode":1,"block":16384}`: the pins and the block size. Firmware without this feature replies `ERR command`. |
| `SPI <command>` | The reply of `<command>`. For `CAP`, `CAP16`, `CAP20` and `RXRUN`, the payload after each `DATA` line comes over SPI. |

The prefix counts for one command only. `ERR spi` means that the SPI driver could not start.

## Wiring

The chip is the slave. The host drives clock and select, the board drives data and ready.

| Chip | Clock | Data (MISO) | Select | Ready |
| --- | --- | --- | --- | --- |
| ESP32 | 18 | 19 | 5 | 4 |
| ESP32-C2, C3 | 6 | 2 | 10 | 3 |
| ESP32-C5 | 8 | 9 | 10 | 24 |
| ESP32-C6 | 6 | 2 | 7 | 3 |
| ESP32-C61 | 6 | 2 | 23 | 22 |
| ESP32-H2 | 4 | 0 | 1 | 10 |
| ESP32-S2, S3 | 12 | 13 | 10 | 9 |
| ESP32-S31 | 20 | 22 | 23 | 21 |

Connect ground too, and keep the wires short. To use other pins, change the table in `main/common/burst_spi.c`.
From the first `SPI` command until the next restart, `GPIO` no longer controls these pins.

## Speed

Measured with a Raspberry Pi 5 and wires of a few centimeters, `CAP16` with 16380 samples:

| Board | Fastest clock without errors | One capture over SPI | Over the serial port |
| --- | --- | --- | --- |
| ESP32-WROOM-32D | 12.5 MHz | 31 ms | 1431 ms (UART bridge at 230400 baud) |
| Seeed XIAO ESP32-C5 | 25 MHz | 15 ms | 45 ms (native USB) |

The other chips build but have not been tried on hardware. Start at 8 MHz or less there.

## Reading a capture

1. Send for example `SPI CAP16 4096 0` and read the `DATA <samples> <crc32> <us>` line.
2. The payload has the same bytes as over the serial port, in blocks of 16384 bytes. The last block is shorter, rounded up to
   a multiple of 4 bytes.
3. For each block, wait for a rising edge on the ready line, then read exactly that many bytes in one transaction in SPI
   mode 1, most significant bit first. Select stays low from the first byte to the last.
4. Check the CRC32 over the payload without the rounding.

A block that is not read within a second, or only in part, ends the capture. The next command works as usual.

[tools/spi_capture.py](../tools/spi_capture.py) does this on a Raspberry Pi:

```sh
python3 tools/spi_capture.py /dev/ttyACM0 --ready 26 --count 100
```
