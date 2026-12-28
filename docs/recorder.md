# `REC`: gap-free recording (ESP32-C5)

`CAP16` fills 16,380 samples of SRAM, stops, and then spends about 45 ms on USB, so it hears 2 to 8 % of the time. `REC` never
stops the receiver. It drops the silence on the chip, keeps what is left in memory and sends it over native USB or SPI meanwhile.

It needs a C5 and its native USB port. PSRAM is found and used by itself, whatever its size; without any, a small buffer in SRAM does its
work (see [Memory](#memory)). Tested with an 8 MB ESP32-C5HR8. `CAPS` lists `REC` when it is available.

## Commands

| Command | Meaning |
| --- | --- |
| `REC <ms> <rate_code> [squelch] [bits] [burst] [link]` | Record for `ms` milliseconds (0: until any byte from the host). `rate_code` 2 to 5: 20, 10, 8, 4 MS/s; 6 and 7: 2 and 1 MS/s, where `CAPS` lists `REC1M`. `squelch`: tenths of a dB above the noise floor; 0 or none keeps everything. `bits`: 8 (default), or 4 at 8 MS/s and less, which takes half the room (10 MS/s is accepted, but a long signal loses about a third there). `burst` (needs a squelch): keep only about the first so many microseconds of each burst, rounded up to blocks of 64 samples; what is cut counts neither as kept nor as lost. `CAPS` lists `REC4` when `bits` and `burst` are known. `link`: 0 sends the frames over USB, 1 over SPI, 2 over SPI with data half a clock earlier. `CAPS` lists `SPI` when that is possible. |
| `REC <ms> <rate_code> <squelch> <bits> <burst> <link> <mhz2> <period> <packet> <longest> <settle>` | The same, on two 5 GHz frequencies in turn; see below. `CAPS` lists `RECHOP`. |
| `SPITEST <KiB> <mode>` | Known data over SPI, without the radio. Mode 1 and 2 as `link`. 3: the chip clocks itself on three unwired pins (GPIO0, 1, 23) and compares. Ends with `SPITESTEND {json}`; any byte from the host stops it. |
| `USBTEST <KiB> <mode>` | Speed test. Mode 0: the normal reply path. 1: LL write call without flushes. 2: register writes. |
| `MEM?` | Free internal RAM, PSRAM and FIFO size, as JSON |

Tuning, gain and bandwidth stay as set. Any byte from the host ends a recording early.

## Reply

1. `REC {json}` with `mhz`, `hz`, `ms`, `squelch_db`, `floor_dbfs`, `dc` (10-bit units), `bits`, `burst_us`, `spi` (bytes a block, 0 over USB) and `fifo` (bytes).
2. Binary frames.
3. `RECEND {json}`.

| Offset | Bytes | Frame field (little-endian) |
| --- | --- | --- |
| 0 | 4 | ASCII `IQR1` |
| 4 | 4 | Frame sequence; frames dropped because the FIFO was full count too |
| 8 | 8 | Index of the first sample since the start of the run |
| 16 | 2 | Samples in the frame |
| 18 | 1 | Gain index of the first sample |
| 19 | 1 | Bit 0: samples before this frame were lost, not merely quiet. Bit 1: received on the second frequency |
| 20 | 4 | Sum of the payload's 32-bit words |
| 24 | 4 | Samples lost so far |
| 28 | 4 | Spare |
| 32 | 2N | int8 I, −Q pairs, as `CAP16` sends them |

With 4 bits the magic is `IQR4`, and bytes 32 to 63 hold the scale of each block of 64 samples (unused ones are 0), included in the sum.
The payload follows, one byte a sample: I in the low half, −Q in the high half. A code c from 0 to 15 in a block of scale k stands for
(c − 7.5) · 2 · 2^(k/2) + `dc`, in 10-bit units; divide by 4 for the units of the 8-bit samples.

`RECEND`: `status` is `ok`, `late` (a bank switch came too late), `start` or `end` (a sample is missing at a switch) `host` (nobody read for
3 s), `stall` (the receiver stood still) or `dma` (a transfer never ended). `samples` is the length of the run (the last 128 to 191 samples received are held back for the squelch and not counted), `kept` what passed the squelch, `lost` what passed but could not be stored, `unfinished` how many
halves ran out of CPU time, `dma_retries` how many transfers were started again after 0.5 ms, `kcycles` where the
processing time went, in thousands of cycles: idle, squelch, selection, packing with storing, USB.

## Two frequencies in turn

Some links send every packet on the other one of two channels, too far apart for one recording. With `mhz2` the recorder follows them: it
starts on the tuned frequency and changes after each packet. Both frequencies lie between 5150 and 5900 MHz, the rate is 8 or 4 MS/s
(code 4 or 5), and the times are in microseconds:

- `period`: from the start of a packet to the start of the next one, on the other frequency (2,500 to 100,000).
- `packet`: a burst at least this long is a packet; shorter ones are ignored. 0 changes by the clock alone.
- `longest`: how long after a packet's start the change comes, so more than the longest packet with its answer.
- `settle`: what to leave out after a change, while the synthesizer settles. 40 µs were enough.

After the first packet the changes run by the clock, and each packet heard within 1/16 of a period of its place corrects it. After six places
without a packet the recorder stays where it is until it hears one. The reply's header has `mhz2`, `floor2_dbfs` and `dc2` too, and
`RECEND` has `hops` and `hop_max` (the longest change, in CPU cycles).

The dump engine keeps running. The PHY tunes both frequencies the ordinary way before the run and the synthesizer's registers are
remembered; a change only writes those (`lo_hop.c`).

If the two channels both fit into the recorded bandwidth, record them without this: the recorder can take the other channel's packet for
its own and then stays out of step. A link with channels far apart has not been tried yet.

## Memory

| Board | FIFO | Block over SPI |
| --- | --- | --- |
| With PSRAM | the largest free block of it, so nearly all: about 8 MB or 2 MB | 16,384 bytes |
| Without | the SRAM between the static data and `0x40820000`, about 26 KB | 4,096 bytes |

The header's `fifo` and `spi`, and `MEM?`, say what a board has. Without PSRAM the FIFO holds 12 ms or so at 2 MB/s, so the host must fetch
blocks without longer pauses; what doesn't fit is counted as lost. It has to lie there because the CPU can't reach the rest of the SRAM while
the dump engine owns it. That part is set aside at boot, and given to the heap on a board with PSRAM. Between recordings `SPEC` keeps its buffers in it.

Whether a run can go on for ever is a matter of the link, not of the memory. SPI carries 3.8 to 3.9 MB/s at 33 MHz:

| Everything, no squelch | needs |
| --- | --- |
| 4 MS/s, 4 bits | 4.1 MB/s: just too much |
| 2 MS/s, 4 bits | 2.1 MB/s |
| 2 MS/s, 8 bits | 4.1 MB/s: just too much |
| 1 MS/s, 8 bits | 2.0 MB/s |

2 and 1 MS/s are the 4 MS/s stream halved once or twice by filters on the chip (`decimate.h`). The middle 64 % of the band is flat within
0.04 dB, and what folds back into it is 45 dB down or more. The gain index is that of the first of every 64 samples received. The dump engine itself doesn't filter: at 4 MS/s, and so
at the slower rates, the noise and signals within the analog filter's 11 MHz fold in, which raises the noise by about 4 dB against 8 MS/s and more.

Measured over SPI, 60 s each with no squelch, on 28 December 2026. "Without" is the same 8 MB board with `CONFIG_SPIRAM` off:

| Run | lost with PSRAM | lost without |
| --- | --- | --- |
| 1 MS/s, 8 bits | nothing | nothing |
| 2 MS/s, 4 bits | nothing, FIFO at most 54 KB | 0.01 to 0.05 %, when the host paused |
| 4 MS/s, 4 bits | 4 %, from when the FIFO was full | 13 % |

## SPI

USB carries about 1 MB/s. With `link` 1 or 2 the frames go out over SPI instead, while the replies stay on USB. The chip is the slave (SPI2,
mode 0): clock GPIO8, data out GPIO9, select GPIO10, ready GPIO24 (D8, D9, D10 and D5 on a Seeed XIAO). The pins are only driven during a
recording or test. The DMA reads the FIFO directly.

Every change of level on the ready line means that one block waits. The host then clocks exactly one block with one select: 16,384 bytes, or 4,096 without PSRAM (`spi` in the reply's header):

| Offset | Bytes | Block field (little-endian) |
| --- | --- | --- |
| 0 | 4 | ASCII `SPB1` |
| 4 | 4 | Block number, from 0 |
| 8 | 4 | Payload bytes; the rest of the block is filler |
| 12 | 4 | Exclusive or of the three words above and `0x5a5aa5a5` |
| 16 | 16 | Spare |
| 32 | up to 16,352 (4,064) | Frames, as over USB; they run on from block to block |

A block that isn't full goes out 20 ms after the last one. If the host stops early, the same bytes are offered again under the same
number. `RECEND` comes over USB once every block has been fetched, with `spi_blocks`, `spi_cut` (stopped early) and `spi_starved` (the DMA
fell behind the clock).

## How it works

- The dump engine writes a circular buffer of 16,384 samples. The memory behind it is swapped between two SRAM banks every 8192 samples,
  so one half is processed while the other fills.
- Marker words around every switch locate the exact last and first sample of each half. Each half has to start where the one before
  ended; otherwise the run stops with an error. So `ok` means that the sample numbering has no hidden gaps.
- A half is cut into blocks of 64 samples. Blocks over the squelch are kept, with two on either side. The floor is the 25th percentile
  of the block powers in a snapshot taken just before the run.
- Kept blocks are packed to 8 bits in place and go to the FIFO by DMA. If it is full, frames are dropped and counted.
- With 4 bits, each block's step size follows its largest value, in steps of 3 dB at 4 MS/s and
  6 dB at the faster rates, so a weak burst on its own keeps most of its
  detail. The rounding noise is about 20 dB below a block's strongest signal (15 dB for the weakest ones), against 20 to 48 dB with 8 bits:
  something weak beside something strong suffers most.
- Interrupts are off during a run, and the heap in the lent SRAM block is out of reach. Everything needed lives below `0x40820000`: in the
  scratch memory of `SPEC`, and in IRAM.

- The Wi-Fi MAC's reception is off during a run. Its receive buffers and their descriptors lie in the lent block; before this was done, about
  1 run in 20 ended with a restart of the chip (a broken heap), and `SURVEY` could go deaf until one. 150 runs of 0.7 s since: none.

## Measured

On a Seeed XIAO ESP32-C5 at 5731 MHz, 25 December 2026 (build `66d94c9`):

| Run | Result |
| --- | --- |
| 4, 8, 10 MS/s, no squelch, 0.1 s | no sample lost |
| 8 MS/s, no squelch, 0.5 s | no sample lost, FIFO 92 % full |
| 8 MS/s, 6 dB, 5 s of a TDMA audio link | 40.0 million samples, 2.48 million kept, none lost |
| 20 MS/s, 8 dB, 3 s | 60.0 million samples, 2.86 million kept, 1,984 lost |
| 4 bits, 8 MS/s, no squelch, 0.9 s (build `c3c3077`) | no sample lost |
| 4 bits, 8 MS/s, 6 dB, 5 s of the same link playing music | 11.2 million kept, none lost; with 8 bits 4.7 million lost |
| 4 bits, 4 MS/s, 6 dB, first 580 µs of each burst, 60 s | 42.9 million kept, none lost, 760 kB/s, FIFO at most 11 KB |
| 4 bits, 10 MS/s, no squelch | a third lost: too little CPU time |
| USB: normal replies / LL call / register writes | 1.02 / 0.76 / 1.01 MB/s |

Free internal RAM falls by 16 KB with the first `SURVEY` (its tables stay allocated) and then stays put over further surveys and recordings.

40 MS/s was tried and left out: a half lasts 205 µs, the squelch alone takes a good part of it, and PSRAM takes only about 33 MB/s
(16 million samples a second). Runs kept nothing or ended with `late`.
