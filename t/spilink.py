"""The ESP32s' fast way out: SPI instead of USB, for an ESP32-C5's recordings and an original ESP32's captures (wiring and block
format: docs/esp32-spi.md).

The Pi is the SPI master. The board offers blocks of 16 KiB (4 KiB if it has no PSRAM) and changes the level of its "ready" line for each one, so every
edge stands for exactly one block. Commands and replies stay on USB. (An original ESP32 offers one block of 32 KiB for each capture, and
its clock comes from a Pi 5's programmable I/O, which can use any pin.) Only the standard library is needed: spidev, the programmable I/O and
the GPIO character device are plain ioctls."""
import array, ctypes, fcntl, glob, json, os, queue, select, struct, sys, threading, time, weakref, zlib

DEV = os.environ.get("AIRSCAN_SPI", "/dev/spidev1.0")
READY = int(os.environ.get("AIRSCAN_SPI_READY", "26"))   # GPIO number, header pin 37
PIO = "/dev/pio0"
PINS_ESP32 = tuple(map(int, os.environ.get("AIRSCAN_ESP32_PINS", "5,13,12,6").split(",")))   # GPIO of clock, data, select, ready: header pins 29, 33, 32, 31
BLOCK = 16384
HEAD = struct.Struct("<4sIII16x")
# 50 MHz is left out: it passes short tests, and then damages a third of a recording's blocks (docs/esp32-spi.md).
SPEEDS = (33_400_000, 25_000_000, 20_000_000, 12_500_000, 5_000_000)   # a Pi 5 divides 200 MHz by an even number

_SPI_MESSAGE, _SPI_MODE = 0x40206B00, 0x40016B01
_CHIPINFO, _GET_LINE = 0x8044B401, 0xC250B407
_INPUT, _RISING, _FALLING, _PULL_DOWN = 1 << 2, 1 << 4, 1 << 5, 1 << 9


def parse(raw):
    """(block number, payload) of one block; None if its header is damaged or isn't one."""
    magic, seq, n, check = HEAD.unpack_from(raw)
    if magic != b"SPB1" or check != 0x31425053 ^ seq ^ n ^ 0x5A5AA5A5 or n > len(raw) - HEAD.size: return None
    return seq, raw[HEAD.size:HEAD.size + n]


def _header_chip():
    """The GPIO chip that holds the 40-pin header; its number differs between kernels."""
    for path in sorted(glob.glob("/dev/gpiochip*")):
        try:
            fd = os.open(path, os.O_RDWR | os.O_CLOEXEC); b = bytearray(68)
            try: fcntl.ioctl(fd, _CHIPINFO, b)
            finally: os.close(fd)
        except OSError: continue
        if bytes(b[32:64]).split(b"\0")[0] in (b"pinctrl-rp1", b"pinctrl-bcm2711", b"pinctrl-bcm2835"): return path
    raise OSError("no GPIO header found")


_open = weakref.WeakSet()


def _forked():
    """A forked helper process gets copies of the files, and the kernel keeps the ready line taken until all are closed."""
    for link in list(_open): link.close()


os.register_at_fork(after_in_child=_forked)


class Link:
    """late: take each bit at the clock edge on which the board already moves to the next one, half a clock later than SPI mode 0
    has it. The board's answer is a few nanoseconds behind the clock, so that bit is still there, and fast clocks get twice the time."""
    size, speeds, ways = BLOCK, SPEEDS, (True, False)          # ways: the values of late worth trying
    def __init__(self, dev=None, line=None, hz=None, late=True):
        dev, line, hz = dev or DEV, READY if line is None else line, hz or self.speeds[-1]
        self.hz, self.late, self.bad, self.expect, self._mode = hz, late, [], 0, None
        self.gpio = None; self.spi = os.open(dev, os.O_RDWR | os.O_CLOEXEC); _open.add(self)
        try:
            chip = os.open(_header_chip(), os.O_RDWR | os.O_CLOEXEC)
            try:
                req = bytearray(592); struct.pack_into("<I", req, 0, line); req[256:267] = b"air-scanner"
                struct.pack_into("<Q", req, 288, _INPUT | _RISING | _FALLING | _PULL_DOWN); struct.pack_into("<II", req, 560, 1, 64)
                fcntl.ioctl(chip, _GET_LINE, req); self.gpio = struct.unpack_from("<i", req, 588)[0]
            finally: os.close(chip)
        except BaseException: self.close(); raise
        self.buf = ctypes.create_string_buffer(self.size)
        try: self.setup()
        except BaseException: self.close(); raise

    def setup(self):
        try: self.piece = min(self.size, int(open("/sys/module/spidev/parameters/bufsiz").read()))      # what the driver takes at once
        except (OSError, ValueError): self.piece = 4096

    def close(self):
        for fd in (self.spi, self.gpio):
            if fd is not None: os.close(fd)
        self.spi = self.gpio = None

    def sized(self, head):
        """A board without PSRAM offers smaller blocks; its reply to the command says how large they are."""
        n = head.get("spi") or BLOCK
        if not HEAD.size < n <= BLOCK: raise RuntimeError(f"SPI blocks of {n} bytes")
        self.size = n

    def start(self):
        """Before a command that uses the link: forget edges left over from the last one."""
        while select.select([self.gpio], [], [], 0)[0]: os.read(self.gpio, 48 * 64)
        self.expect = self.pending = 0; self.bad = []
        self.ready()

    def ready(self):
        """Set the bus to the clock and mode of the next blocks."""
        if self._mode != self.late: fcntl.ioctl(self.spi, _SPI_MODE, struct.pack("B", self.late)); self._mode = self.late

    def fetch(self):
        """Clock one block out of the board."""
        for at in range(0, self.size, self.piece):             # one after the other, with the board selected all along
            n = min(self.piece, self.size - at)
            fcntl.ioctl(self.spi, _SPI_MESSAGE, struct.pack("<QQIIHBBBBBB", 0, ctypes.addressof(self.buf) + at, n, int(self.hz), 0, 8, at + n < self.size, 0, 0, 0, 0))
        return self.buf.raw[:self.size]

    def block(self, timeout):
        """The next block's payload, or None if none is ready in time. b"" for a damaged one."""
        if not self.pending:
            if not select.select([self.gpio], [], [], timeout)[0]: return None
            self.pending = len(os.read(self.gpio, 48 * 64)) // 48
        self.pending -= 1
        got = parse(self.fetch())
        if got is None or got[0] != self.expect: self.bad.append(self.expect); self.expect += 1; return b""
        self.expect += 1
        return got[1]

    def damaged(self, blocks):
        """How many of a recording's `blocks` came damaged. The board lets go of the ready line at the end, which can look like one more."""
        return sum(q < blocks for q in self.bad)

    def slower(self):
        """One step down after errors. False: it was at the lowest speed already."""
        below = [h for h in self.speeds if h < self.hz]
        if below: self.hz = below[0]
        return bool(below)

    def __str__(self): return f"SPI {self.hz / 1e6:.0f} MHz"


def _pio(nr, layout, *values):
    """(ioctl number, argument) of the rp1-pio driver."""
    b = bytearray(struct.pack(layout, *values)); return (3 if nr == 42 else 1) << 30 | len(b) << 16 | 102 << 8 | nr, b


def spi_program(half):
    """A state machine that reads as an SPI master: it takes the number of bits less one, selects the board, and clocks them in with `half` cycles
    (3 to 16) for each half of the clock. The board brings a bit on the rising edge; it is taken in the last cycle before the next one, which
    leaves the board's answer nearly a whole clock to arrive. The side-set pin is the clock, the set pin the select line."""
    nop, take, high, wait = 0xA042, 0x4001, 1 << 12, lambda n: n << 8
    bit = [nop | wait(half - 2), take]
    return [0x80A0, 0x6020, 0xE000 | wait(15), nop | wait(15),             # pull; out x, 32; select
            0x0040 | 10 | high | wait(half - 1), *bit,                     # 4: jmp x-- to 10, or go on with the last bit
            nop | wait(15), 0xE001 | wait(15), 0x0000,                     # let go of the board; from the top
            *bit]                                                          # 10: wraps to 4


class Snapshots(Link):
    """An original ESP32's captures, one block each. That chip works in SPI mode 1: the first bit appears with the first clock edge."""
    size, ways = 32 + 32768 + 8, (False,)
    speeds = (20_000_000, 14_300_000, 12_500_000, 10_000_000, 8_300_000, 5_000_000, 2_500_000)       # Espressif names 10 MHz as the most

    def __init__(self, dev=None, pins=None, hz=None):
        *self.pins, line = pins or PINS_ESP32
        super().__init__(dev or PIO, line, hz, False)

    def sized(self, head): pass                             # always one capture

    def _do(self, nr, layout, *values): return fcntl.ioctl(self.spi, *_pio(nr, layout, *values))

    def setup(self):
        self.sm = self._do(20, "<H", 0); self.at = None; clock, data, select = self.pins
        self.broken = True                                  # nothing set up for the samples yet
        self._idle()
        self._do(36, "<HxxII", self.sm, 1 << select | 1 << clock, 1 << select | 1 << clock | 1 << data)
        for pin in (select, clock, data): self._do(51, "<HH", pin, 7)
        self._do(52, "<HBB", data, 0, 1)

    def _idle(self):
        """Let go of the board, clock low."""
        clock, _, select = self.pins; self._do(35, "<HxxII", self.sm, 1 << select, 1 << select | 1 << clock)

    def ready(self):
        if self._mode == self.hz and not self.broken: return
        half = round(100e6 / self.hz); div = -(-half // 16); half //= div                   # the state machines run at 200 MHz
        self._do(37, "<HBB", 1 << self.sm, 0, 0); self._idle()
        if self.at is not None: self._do(12, "<HH", 12, self.at); self.at = None
        self.at = at = self._do(11, "<HH32H", 12, 0xFFFF, *spi_program(half), *[0] * 20); clock, data, select = self.pins
        self._do(30, "<HHIIII", self.sm, at, div << 16, (at + 4) << 7 | (at + 11) << 12,
                 1 << 16 | 1 << 19, select << 5 | clock << 10 | data << 15 | 1 << 26 | 1 << 29)      # words of 32 bits, the first bit on top
        self._do(33, "<H", self.sm)
        self._do(0, "<HHHH", self.sm, 1, self.size - 8, 1)       # one buffer for the block: the kernel logs a needless warning for each one
        self._do(37, "<HBB", 1 << self.sm, 1, 0); self._mode, self.broken = self.hz, False

    def fetch(self):
        """The driver hands the samples over four words at a time, so the block's last two, which are filler, are read by hand."""
        n = self.size - 8; self.broken = True
        self._do(41, "<HBxI", self.sm, 1, 8 * self.size - 1)
        self._do(1, "<HHHxxQ", self.sm, 1, n, ctypes.addressof(self.buf))
        for _ in range(2): self._do(42, "<HBxI", self.sm, 1, 0)
        self.broken = False
        words = array.array("I", self.buf.raw[:n]); words.byteswap()
        return words.tobytes() + bytes(8)

    def capture(self, dev, samples, rate):
        """(I and Q as signed bytes, microseconds it took). A damaged block is asked for once more: the board still has it."""
        self.start(); _, n, crc, us = dev.cmd(f"CAPSPI {samples} {rate}").split()
        for again in (False, True):
            if again: self.start(); dev.cmd("CAPSPI?")         # nothing in between: any other command lets go of the capture
            b = self.block(0.6)
            if b is None: break
            if len(b) == 2 * int(n) and zlib.crc32(b) == int(crc, 16): return b, int(us)
        raise RuntimeError("the capture came damaged over SPI" if b is not None else "no capture came over SPI")


class Reader:
    """Fetch blocks on a thread of their own, so that the link keeps going while the ones before are taken apart."""
    def __init__(self, link):
        self.link, self.q, self.stop = link, queue.Queue(2048), threading.Event()
        self.switch = sys.getswitchinterval()
        if link.size < BLOCK: sys.setswitchinterval(5e-4)     # such a board bridges about 10 ms, and Python's threads take turns every 5
        self.t = threading.Thread(target=self._run, name="spi", daemon=True); self.t.start()

    def _run(self):
        while not self.stop.is_set():
            try: b = self.link.block(0.05)
            except Exception as e: b = e
            if b is None: continue
            while not self.stop.is_set():                 # full: the board's memory takes up the rest
                try: self.q.put(b, timeout=0.05); break
                except queue.Full: pass
            else: self.q.queue.append(b)
            if isinstance(b, Exception): return

    def get(self, timeout):
        """The next payload (b"" for a damaged block), or None if none came in time."""
        try: b = self.q.get(timeout=timeout) if timeout else self.q.get_nowait()
        except queue.Empty: return None
        if isinstance(b, Exception): raise b
        return b

    def close(self): self.stop.set(); self.t.join(); sys.setswitchinterval(self.switch)


def test(dev, link, kib):
    """Time `kib` of known data through the link, on the board's command SPITEST. None: no block ever came."""
    import numpy as np
    link.start(); dev.s.write(f"SPITEST {kib} 1\n".encode())
    head = dev.s.readline().decode(errors="replace").strip()
    if not head.startswith("SPITEST "): raise RuntimeError(f"SPITEST: {head}")
    head = json.loads(head[8:]); link.sized(head); n = head["ring"] // 4; ring = (np.arange(n, dtype=np.uint64) * 2654435761 & 0xFFFFFFFF).astype("<u4").tobytes(); ring += ring[:link.size]
    got = wrong = 0; t0 = time.monotonic()
    while got < kib * 1024:
        b = link.block(0.5)
        if b is None: dev.s.write(b"\n"); break
        at = got % (n * 4)
        if not b: wrong += 1; break
        if b != ring[at:at + len(b)]: wrong += 1
        got += len(b)
    dt = time.monotonic() - t0
    if wrong and got < kib * 1024: dev.s.write(b"\n")
    end = dev.s.readline().decode(errors="replace").strip()
    if not end.startswith("SPITESTEND "): raise RuntimeError(f"SPITEST: {end}")
    if not got and not wrong: return None
    end = json.loads(end[11:])
    return dict(hz=link.hz, late=link.late, mb_s=round(got / dt / 1e6, 2), wrong=wrong, ok=not wrong and got == kib * 1024 and not end["cut"], board=end)


def find(dev, say=None, kind=Link, path=DEV, sizes=(1024, 4096)):
    """The link to this board at the fastest clock that carries `sizes` KiB without an error, or None if it isn't wired."""
    if not os.path.exists(path): return None
    link = kind()
    try:
        first = test(dev, link, 64)                       # slowly: is this board on the other end at all?
        if first is None or not first["ok"]:
            if say and first: say(f"SPI is wired but not readable: {first}")
            link.close(); return None
        for link.hz in link.speeds:
            for link.late in link.ways:
                for kib in sizes:
                    r = test(dev, link, kib)
                    if not r or not r["ok"]: break
                if r and r["ok"]:
                    if say: say(f"{link}, {r['mb_s']} MB/s")
                    return link
        link.close(); return None
    except BaseException: link.close(); raise
