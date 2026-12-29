"""Minimal ESP-SDR serial client (burst firmware, UART)."""
import serial, time, zlib, struct, os, secrets

def is_native_usb(port):
    """Is this tty an Espressif native USB-Serial/JTAG port (USB vendor 303a)?"""
    d = os.path.realpath(os.environ.get("AIRSCAN_SYSFS", "/sys") + f"/class/tty/{os.path.basename(port)}/device")
    for _ in range(6):
        p = os.path.join(d, "idVendor")
        if os.path.exists(p):
            try: return open(p).read().strip() == "303a"
            except OSError: return False
        d = os.path.dirname(d)
    return False

class ESPSDR:
    spi = None      # a spilink.Link, where the board is wired for it
    def __init__(self, port="/dev/ttyUSB0", baud=2000000, timeout=3, run_baud=1000000, native=None):
        if native is None: native = is_native_usb(port)
        self.native = native
        if native:
            # Espressif USB-Serial/JTAG (C5, C3, C6, S3...): baud is meaningless, and DTR/RTS must stay as the kernel sets
            # them on open. Driving them low resets the chip, and with DTR low into download mode.
            self.s = serial.Serial(); self.s.port = port; self.s.baudrate = 115200; self.s.timeout = timeout
            self.s.write_timeout = 5; self.s.dtr = True; self.s.rts = True; self.s.open()
            time.sleep(0.3); run_baud = None
        else:
            self.s = serial.Serial(port, baud, timeout=timeout)
            # Opening a CH340 port does not reset the board, and a previous session may
            # have left it at another baud. Pulse EN via RTS (DTR low keeps GPIO0 high).
            self.s.dtr = False
            self.s.rts = True; time.sleep(0.2); self.s.rts = False
            time.sleep(2.5)
        for attempt in range(4):
            try:
                self.sync(); break
            except RuntimeError:
                if attempt == 3: raise
                time.sleep(1)
        if run_baud and run_baud != baud:
            self.set_baud(run_baud)

    def sync(self):
        nonce = str(secrets.randbelow(10**9))
        self.s.write(b"\n")
        time.sleep(0.2)
        self.s.reset_input_buffer()
        self.s.write(f"SYNC {nonce}\n".encode())
        end = time.time() + 5
        buf = b""
        while time.time() < end:
            buf += self.s.read(self.s.in_waiting or 1)
            if f"SYNC {nonce}".encode() in buf:
                self.s.readline()
                return
        raise RuntimeError("no SYNC echo: %r" % buf[-200:])

    def set_baud(self, baud=1000000):
        """CH340 bridges drop bytes at 2 Mbaud; switch both ends to 1 Mbaud."""
        self.s.write(f"BAUD {baud}\n".encode())
        self.s.flush()
        r = self.s.readline().decode(errors="replace").strip()
        time.sleep(0.05)
        self.s.baudrate = baud
        time.sleep(0.05)
        self.s.reset_input_buffer()
        self.sync()
        return r

    def cmd(self, line):
        self.s.write((line + "\n").encode())
        r = self.s.readline().decode(errors="replace").strip()
        if r.startswith("ERR"):
            raise RuntimeError(f"{line}: {r}")
        return r

    def read_exact(self, n):
        out = bytearray()
        while len(out) < n:
            chunk = self.s.read(n - len(out))
            if not chunk:
                raise TimeoutError(f"short read {len(out)}/{n}")
            out += chunk
        return bytes(out)

    def cap16(self, samples, rate_code=0):
        if hasattr(self.spi, "capture"):
            try: data, us = self.spi.capture(self, samples, rate_code)
            except Exception:           # the next one goes slower, and after the lowest clock over the serial port again
                if not self.spi.slower(): self.spi.close(); self.spi = None
                raise
        else:
            _, n, crc, us = self.cmd(f"CAP16 {samples} {rate_code}").split()
            data = self.read_exact(int(n) * 2)
            if zlib.crc32(data) != int(crc, 16):
                raise RuntimeError("CRC mismatch")
        import numpy as np
        a = np.frombuffer(data, dtype=np.int8).astype(np.float32).reshape(-1, 2)
        return (a[:, 0] - 1j * a[:, 1]), int(us)   # undo the negated Q

    def close(self):
        try: self.cmd("RELEASE")
        except Exception: pass
        if self.spi: self.spi.close(); self.spi = None
        self.s.close()


# ---- on-chip spectrum (SPEC) ----
import numpy as _np

def spec_run(dev, ms, rate_code=0, bins=256, detector=0, mirror=True):
    """Run SPEC for `ms` milliseconds. Returns (center_MHz, sample_rate, list of (ffts, flags, gainmeta, power_dB array))."""
    dev.s.write(f"SPEC {ms} 1 1 {detector} {rate_code} {bins}\n".encode())
    head = dev.s.readline().decode(errors="replace").split()
    if not head or head[0] != "SPEC":
        raise RuntimeError(f"SPEC start: {head}")
    nb, rate, _, mhz = int(head[1]), int(head[2]), head[3], int(head[4])
    flen = 28 + nb + 4
    buf = bytearray(); frames = []; end = None
    deadline = time.time() + ms / 1000 + 4
    while time.time() < deadline:
        buf += dev.s.read(dev.s.in_waiting or 1)
        while True:
            j = buf.find(b"SPC1"); k = buf.find(b"SPECEND")
            if k >= 0 and (j < 0 or k < j):
                nl = buf.find(b"\n", k)
                if nl < 0: break
                end = bytes(buf[k:nl]).decode(); del buf[:nl + 1]; break
            if j < 0 or len(buf) < j + flen: break
            fr = bytes(buf[j:j + flen])
            if zlib.crc32(fr[:-4]) == struct.unpack("<I", fr[-4:])[0]:
                ffts, flags, gm = struct.unpack_from("<HBB", fr, 20)
                mult = fr[27] or 2
                p = _np.frombuffer(fr, dtype=_np.uint8, count=nb, offset=28).astype(_np.float32) / mult
                # ESP32 on-chip FFT runs on (I,-Q) so the spectrum is mirrored about the LO;
                # reverse it (k -> N-k) before centring. Verified against raw I/Q (corr 0.84 vs ~0).
                if mirror:
                    p = _np.roll(p[::-1], 1)
                frames.append((ffts, flags, gm, _np.fft.fftshift(p)))
                del buf[:j + flen]
            else:
                del buf[:j + 4]
        if end: break
    if not end:
        raise RuntimeError("no SPECEND")
    return mhz, rate, frames, end

def freq_axis(center_mhz, rate, bins):
    return center_mhz + (_np.arange(bins) - bins // 2) * (rate / 1e6 / bins)


# ---- gap-free recording (REC, ESP32-C5 with PSRAM) ----
REC_HEADER = struct.Struct("<4sIQHBBIII")          # magic, seq, index, samples, gain, flags, sum, lost, spare

def rec_unpack4(data, dc):
    """The samples of an IQR4 frame as int8 pairs like an IQR1 frame's: every block of 64 has its own step size."""
    scale = _np.frombuffer(data, _np.uint8, 32); b = _np.frombuffer(data, _np.uint8, offset=32).reshape(-1, 64)
    step = (0.5 * 2 ** (scale[:len(b)] / 2))[:, None, None]                                    # 2 * 2^(k/2) in the 10-bit units of dc, a quarter of that in 8-bit ones
    c = _np.stack([b & 15, b >> 4], 2) - 7.5
    return _np.clip(_np.rint(c * step + _np.asarray(dc) / 4), -128, 127).astype(_np.int8).reshape(-1)

def rec_run(dev, ms, rate_code, squelch_db=0, on_frame=None, stall=8, raw=False, bits=8, burst_us=0, on_quiet=None, usb=False, hop=None):
    """Record `ms` milliseconds (0 = until on_frame returns False) without gaps. squelch_db: keep only what is that far above
    the noise floor, with a few microseconds either side; 0 keeps everything, which fills the board's 8 MB in about 4.2
    million samples, unless they leave as fast as they come. rate_code 6 and 7 (firmware with REC1M): 2 and 1 MS/s. Returns (start info, frames, end info); a frame is (first sample number, complex64 samples,
    flags, samples lost before it).
    bits=4 (firmware with REC4, 8 MS/s at most) takes half the room, so a busy signal lasts longer, for coarser samples.
    burst_us (same firmware, needs a squelch): keep only about that much of the start of each burst.
    on_quiet is asked whenever nothing has come for a serial timeout; False ends the recording too.
    With dev.spi set (spilink.Link), the frames come over SPI, several times as fast as USB. usb=True: over USB all the same.
    hop=(MHz, period, packet, longest, settle), times in microseconds (firmware with RECHOP, both frequencies at 5 GHz): follow a link that sends its
    packets on two frequencies in turn, dev's and this one. A burst of at least `packet` is one; the board changes over `longest` after its start and leaves out
    the next `settle`. packet=0 changes over every `period`, whatever is heard. Samples stay numbered straight on; frames with flag 2 are from the second frequency.
    With on_frame, frames are passed to it as they arrive and not collected. raw: samples as int8 I, Q pairs (n x 2)."""
    import json, re
    spi = None if usb else getattr(dev, "spi", None); more = f" {bits} {burst_us} 1" if spi else f" {bits} {burst_us}" if burst_us else f" {bits}" if bits != 8 else ""
    if hop: more = f" {bits} {burst_us} {int(bool(spi))} " + " ".join(str(int(round(v))) for v in hop)
    if spi: spi.start()
    dev.s.write(f"REC {ms} {rate_code} {int(round(squelch_db * 10))}{more}\n".encode())
    head = dev.s.readline().decode(errors="replace").strip()
    if not head.startswith("REC "): raise RuntimeError(f"REC start: {head}")
    head = json.loads(head[4:])
    buf = bytearray(); at = 0; frames = []; bad = 0; seq = None; missing = 0; last = time.time(); stopped = False; t0 = time.time(); nbytes = 0; tail = b""
    text = bytearray()                             # over USB meanwhile, when the frames take the other way
    def over_spi():                                # as a read of the port: b"" when nothing came for its timeout
        until = time.time() + (getattr(dev.s, "timeout", None) or 3)
        while time.time() < until:
            b = blocks.get(0.05)
            if b: return b
            if dev.s.in_waiting: text.extend(dev.s.read(dev.s.in_waiting))
            if b is None and text.endswith(b"\n"):         # the board ends a recording only once every block is fetched
                blocks.close(); rest = []
                while (b := blocks.get(0)) is not None: rest.append(b)
                rest.append(bytes(text)); text.clear(); return b"".join(rest)       # once: after a crash this is no end but the start-up text
        return b""
    if spi: from spilink import Reader; spi.sized(head); blocks = Reader(spi)
    try:
        while True:
            chunk = over_spi() if spi else dev.s.read(max(1, min(dev.s.in_waiting, 1 << 20)))
            if chunk: buf += chunk; last = time.time(); nbytes += len(chunk); tail = (tail + chunk)[-8192:]
            elif not stopped and on_quiet and on_quiet() is False: dev.s.write(b"\n"); stopped = True; last = time.time(); stall = 8
            elif time.time() - last > stall:
                left = bytes(tail + text)[-300:].decode("ascii", "replace")         # what the board said last: after a crash, its reason
                try: dev.sync(); alive = "the board still answers"           # so its recording never started, or its end got lost
                except Exception: alive = "the board doesn't answer either"
                raise TimeoutError(f"REC: nothing for {stall} s, {nbytes} bytes so far{f', the last ones {left!r}' if left else ''}; {alive}")
            if b"rst:0x" in tail and (why := re.findall(rb"Guru Meditation[^\r\n]*|assert failed:[^\r\n]*|abort\(\) was called[^\r\n]*|MEPC *: *\w+|MTVAL *: *\w+|rst:0x\w+ \(\w+\)", tail)) and why[-1].startswith(b"rst"):       # a crash, and its start-up text
                raise RuntimeError("REC: the board restarted: " + ", ".join(w.decode() for w in why))
            while len(buf) - at >= 8:
                if buf[at:at + 4] in (b"IQR1", b"IQR4"):
                    if len(buf) - at < REC_HEADER.size: break
                    _, sq, idx, n, gain, flags, total, lost, _ = REC_HEADER.unpack_from(buf, at)
                    four = buf[at + 3] == 52; end = at + REC_HEADER.size + (32 + n if four else 2 * n)
                    if len(buf) < end: break
                    data = bytes(buf[at + REC_HEADER.size:end]); at = end
                    if int(_np.frombuffer(data, "<u4").sum(dtype=_np.uint64)) & 0xffffffff != total: bad += 1; continue
                    if seq is not None and sq != (seq + 1) & 0xffffffff: missing += (sq - seq - 1) & 0xffffffff
                    seq = sq
                    a = rec_unpack4(data, head["dc2" if flags & 2 else "dc"]) if four else _np.frombuffer(data, _np.int8)
                    if raw: a = a.reshape(-1, 2).copy(); a[:, 1] = -_np.maximum(a[:, 1], -127)          # the board sends I, -Q
                    else: a = a.astype(_np.float32); a = (a[0::2] - 1j * a[1::2]).astype(_np.complex64)
                    fr = (idx, a, flags, lost)
                    if on_frame is None: frames.append(fr)
                    elif on_frame(fr) is False and not stopped: dev.s.write(b"\n"); stopped = True
                elif buf[at:at + 6] == b"RECEND":
                    nl = buf.find(b"\n", at)
                    if nl < 0: break
                    end = json.loads(buf[at + 7:nl])
                    end.update(bad_frames=bad, missing_frames=missing, wall_s=round(time.time() - t0, 3), bytes=nbytes, bad_blocks=spi.damaged(end.get("spi_blocks", 1 << 32)) if spi else 0)
                    return head, frames, end
                else:                                  # a corrupted stream: look for the next frame
                    bad += 1
                    nx = [i for i in (buf.find(b"IQR1", at + 1), buf.find(b"IQR4", at + 1), buf.find(b"RECEND", at + 1)) if i >= 0]
                    at = min(nx) if nx else len(buf) - 7
            if at > 1 << 20: del buf[:at]; at = 0
    finally:
        if spi: blocks.close()

def rec_join(frames):
    """Merge frames that touch into (first sample number, samples) stretches."""
    out = []
    for idx, x, *_ in frames:
        if out and out[-1][0] + out[-1][2] == idx: out[-1][1].append(x); out[-1][2] += len(x)
        else: out.append([idx, [x], len(x)])
    return [(i, _np.concatenate(xs)) for i, xs, _ in out]
