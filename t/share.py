"""share.py timing PORT | share.py spi PORT   (board type is read from INFO; the scanner must not use the port)"""
import collections, fcntl, os, select, struct, sys, time, zlib
import espsdr, spilink
what, port = sys.argv[1:3]
native = espsdr.is_native_usb(port)
d = espsdr.ESPSDR(port, baud=230400, run_baud=None)
def cmd(l):
    try: return d.cmd(l)
    except RuntimeError as e: return str(e)
print(cmd("INFO"), "|", cmd("VERSION?")[:200]); print(cmd("SPI?"))
d.cmd("FREQ 2442")
def plain(n=4096, rate=1): 
    _, k, crc, us = d.cmd(f"CAP16 {n} {rate}").split(); b = d.read_exact(int(k) * 2); assert zlib.crc32(b) == int(crc, 16); return us
def timing(name, count=300):
    for mode in ("FIXED 0", "FIXED 5", "FIXED 100", "FIXED 500", "FIXED 990", "RANDOM"):
        d.cmd("CAPPHASE " + mode); late, tries, err, us = collections.Counter(), collections.Counter(), collections.Counter(), collections.Counter()
        for _ in range(count):
            try: us[plain(1024)] += 1
            except Exception as e: err[str(e)[:60]] += 1; continue
            _, a, b = d.cmd("PHASESTAT").split(); late[int(a)] += 1; tries[int(b)] += 1
        print(f"{name} {mode}: late_us {dict(sorted(late.items()))} misses {dict(tries)} errors {dict(err)} capture_us {dict(us.most_common(4))}", flush=True)
    d.cmd("CAPPHASE OFF")
class C5(spilink.Link):
    full = False                                              # True: sample a whole clock after the board's edge, one bit late
    def mode(self): fcntl.ioctl(self.spi, spilink._SPI_MODE, struct.pack("B", 0 if self.full else 1))
    def get(self, n):
        self.size = n + (4 if self.full else 0); raw = self.fetch()
        if self.full: raw = ((int.from_bytes(raw, "big") << 1) >> 32 & (1 << 8 * n) - 1).to_bytes(n, "big")
        return raw
class Old(spilink.Snapshots):
    size = 16384 + 8; full = False
    def mode(self): self._mode = None; self.ready()
    def get(self, n): return self.fetch()[:n]
def events(l, timeout):
    """rising edges only"""
    end = time.time() + timeout
    while True:
        if l.up: l.up -= 1; return True
        if not select.select([l.gpio], [], [], max(0, end - time.time()))[0]: return False
        b = os.read(l.gpio, 48 * 64); l.up += sum(struct.unpack_from("<I", b, k + 8)[0] == 1 for k in range(0, len(b), 48))
def drain(l):
    l.up = 0
    while select.select([l.gpio], [], [], 0)[0]: os.read(l.gpio, 48 * 64)
def payload(l, size):
    out = b""
    while len(out) < size:
        n = min(16384, (size - len(out) + 3) // 4 * 4)
        if not events(l, 1.0): raise RuntimeError("no ready edge")
        out += l.get(n)
    return out[:size]
BYTES = {"CAP16": lambda n: 2 * n, "CAP20": lambda n: (20 * n + 7) // 8, "CAP": lambda n: 4 * n}
def spi(l, n=16380, rate=1, c="CAP16"):
    drain(l); h = d.cmd(f"SPI {c} {n} {rate}").split(); b = payload(l, BYTES[c](n))
    if zlib.crc32(b) != int(h[2], 16): raise ValueError("crc")
    return b
def many(l, count, **k):
    bad, t = collections.Counter(), time.time()
    for _ in range(count):
        try: spi(l, **k)
        except Exception as e:
            bad[str(e)[:60]] += 1
            if not isinstance(e, ValueError): time.sleep(1.2); d.sync()
            if sum(bad.values()) >= 12: break
    return bad, (time.time() - t) / count * 1000
if what == "timing": timing("before-any-SPI"); d.close(); sys.exit()
print("GPIO before", cmd("GPIO?")); [plain() for _ in range(20)]; print("20 plain captures ok")
l = C5() if native else Old(); l.up = 0; good = []
for full in ((False, True) if native else (False,)):
    for hz in ((5e6, 8.4e6, 10e6, 12.5e6, 14.3e6, 16.7e6, 20e6, 25e6, 33.4e6) if native else (2.5e6, 5e6, 8.3e6, 10e6, 12.5e6, 14.3e6, 16.7e6)):
        l.hz, l.full = int(hz), full; l.mode(); bad, ms = many(l, 40)
        print(f"full={full} {hz/1e6:.1f} MHz: bad {dict(bad)} {ms:.1f} ms", flush=True)
        if not bad: good.append((hz, full))
print("GPIO after", cmd("GPIO?"))
if not good: print("NOTHING WORKED"); d.close(); sys.exit(1)
half = [g for g in good if not g[1]] or good
for hz, full in {max(half), max(good)}:
    l.hz, l.full = int(hz), full; l.mode(); print(f"== {hz/1e6} full={full}")
    for c in ("CAP16", "CAP20", "CAP"):
        for n in (256, 257, 259, 4096, 8191, 8192, 8193, 16379, 16380):
            bad, ms = many(l, 10, n=n, c=c)
            if bad: print("  FAIL", c, n, dict(bad))
    print("  formats and sizes done")
    bad, ms = many(l, 1000 if native else 500); print(f"  long run: bad {dict(bad)} {ms:.1f} ms each", flush=True)
t = time.time(); k = 20 if native else 5; [plain(16380) for _ in range(k)]; print(f"serial: {(time.time()-t)/k*1000:.1f} ms each")
hz, full = max(half); l.hz, l.full = int(hz), full; l.mode()
# RXRUN
drain(l); d.s.write(b"SPI RXRUN 4096 1 10 16\n"); ok = 0
for _ in range(10):
    h = d.s.readline().split(); b = payload(l, 8192); ok += zlib.crc32(b) == int(h[2], 16)
print("RXRUN", ok, "of 10", d.s.readline())
# a host that does not fetch, and one that stops half way
for part in (0, 5000):
    drain(l); d.cmd("SPI CAP16 16380 1")
    if part and native: events(l, 1); l.size = part; l.fetch()
    time.sleep(1.3); d.sync(); print("after an unfetched block" if not part else "after a partial one", dict(many(l, 5)[0]) or "ok"); plain()
s = cmd("SPECCAPS"); print("SPECINFO", cmd("SPECINFO?")[:120])
try: print("SPEC", len(list(espsdr.spec_run(d, 100, 1))) if hasattr(espsdr, "spec_run") else None)
except Exception as e: print("SPEC", repr(e)[:200])
if cmd("PHASESTAT").startswith("PHASE"): timing("after-SPI", 200)
for _ in range(20): plain()
print("plain captures still ok"); bad, ms = many(l, 20); print("SPI still ok", dict(bad)); l.close(); d.close()
