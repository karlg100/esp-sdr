#!/usr/bin/env python3
"""Capture I/Q over SPI on a Linux host such as a Raspberry Pi. See docs/spi.md.

Needs pyserial and the python3-libgpiod package (gpiod 2.x)."""
import argparse
import ctypes
import datetime
import fcntl
import json
import os
import struct
import time
import zlib

import gpiod
from gpiod.line import Bias, Edge
import serial

SPI_MODE, SPI_MESSAGE = 0x40016B01, 0x40206B00  # SPI_IOC_WR_MODE, SPI_IOC_MESSAGE(1)
CHUNK = 4096  # spidev's default limit for one call


class SpiCapture:
    def __init__(self, port, spi, ready_chip, ready_line, hz, baud=2000000):
        self.serial = serial.Serial(port, baud, timeout=2)
        self.hz = hz
        self.spi = os.open(spi, os.O_RDWR)
        fcntl.ioctl(self.spi, SPI_MODE, b'\1')
        rising = gpiod.LineSettings(edge_detection=Edge.RISING, bias=Bias.PULL_DOWN)
        self.ready = gpiod.request_lines(ready_chip, consumer='spi_capture', config={ready_line: rising})
        self.command(f'SYNC {time.time_ns()}', sync=True)
        answer = self.command('SPI?')
        if not answer.startswith('SPI {'):
            raise RuntimeError('This firmware has no SPI output')
        self.info = json.loads(answer[4:])

    def command(self, line, sync=False):
        self.serial.write(line.encode() + b'\n')
        while True:
            raw = self.serial.readline()
            if not raw.endswith(b'\n'):
                raise RuntimeError(f'No answer to {line}')
            answer = raw.decode('ascii', 'replace').strip()
            if not sync or answer.endswith(line):
                return answer

    def block(self, size):
        """One SPI transaction. The board stays selected from the first call to the last."""
        if not self.ready.wait_edge_events(datetime.timedelta(seconds=1)):
            raise RuntimeError('The board offered no SPI block')
        self.ready.read_edge_events(1)
        data = ctypes.create_string_buffer(size)
        for at in range(0, size, CHUNK):
            n = min(CHUNK, size - at)
            keep_selected = at + n < size
            fcntl.ioctl(self.spi, SPI_MESSAGE, struct.pack('<QQIIHBBBBBB', 0, ctypes.addressof(data) + at, n, self.hz,
                                                           0, 8, keep_selected, 0, 0, 0, 0))
        return data.raw

    def capture(self, samples, rate, command='CAP16', bits=16):
        """The payload of one capture, exactly as the serial port would carry it."""
        while self.ready.wait_edge_events(datetime.timedelta(0)):
            self.ready.read_edge_events()
        head = self.command(f'SPI {command} {samples} {rate}').split()
        if head[0] != 'DATA':
            raise RuntimeError(' '.join(head))
        size = (samples * bits + 7) // 8
        data = b''
        while len(data) < size:
            data += self.block(min(self.info['block'], (size - len(data) + 3) // 4 * 4))
        data = data[:size]
        if zlib.crc32(data) != int(head[2], 16):
            raise RuntimeError('CRC error: lower --hz or shorten the wires')
        return data


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('port', help='Serial port of the board')
    parser.add_argument('--baud', type=int, default=2000000)
    parser.add_argument('--spi', default='/dev/spidev0.0')
    parser.add_argument('--chip', default='/dev/gpiochip0', help='GPIO chip of the ready line')
    parser.add_argument('--ready', type=int, required=True, help='GPIO line of the ready line')
    parser.add_argument('--hz', type=int, default=8000000)
    parser.add_argument('--mhz', type=int, default=2442)
    parser.add_argument('--samples', type=int, default=4096)
    parser.add_argument('--rate', type=int, default=0)
    parser.add_argument('--count', type=int, default=1)
    parser.add_argument('--output', help='Write the CAP16 samples of all captures here')
    args = parser.parse_args()
    board = SpiCapture(args.port, args.spi, args.chip, args.ready, args.hz, args.baud)
    if board.command(f'FREQ {args.mhz}') != 'OK':
        parser.error('The board rejected this frequency')
    start, failed, blocks = time.monotonic(), 0, []
    for _ in range(args.count):
        try:
            blocks.append(board.capture(args.samples, args.rate))
        except RuntimeError as error:
            failed += 1
            print(error)
            time.sleep(1.1)  # the board gives an unfetched block up after a second
            board.command(f'SYNC {time.time_ns()}', sync=True)
    took = (time.monotonic() - start) / args.count
    print(f'{args.count} captures, {failed} failed, {took * 1000:.1f} ms each')
    if args.output:
        with open(args.output, 'wb') as f:
            f.write(b''.join(blocks))


if __name__ == '__main__':
    main()
