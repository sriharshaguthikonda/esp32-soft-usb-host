#!/usr/bin/env python3
"""Speed and integrity test over USB/IP using the Flipper Zero CLI (needs an SD card).
   python3 tools/flipper_bench.py [kilobytes]
PC -> Flipper: storage write_chunk (exactly N bytes of raw data),
check: storage md5 on the Flipper against md5 on the PC,
Flipper -> PC: storage read (prints the file contents)."""
import glob
import hashlib
import os
import random
import sys
import termios
import time

KB = int(sys.argv[1]) if len(sys.argv) > 1 else 32
PATH = "/ext/usbip_bench.bin"
dev = sorted(glob.glob("/dev/ttyACM*"))[-1]
fd = os.open(dev, os.O_RDWR | os.O_NOCTTY)
attrs = termios.tcgetattr(fd)
attrs[0] = attrs[1] = attrs[3] = 0
attrs[6][termios.VMIN] = 0
attrs[6][termios.VTIME] = 1  # read() waits up to 0.1 s
termios.tcsetattr(fd, termios.TCSANOW, attrs)


def read_until(marker, timeout):
    buf = b""
    t = time.time()
    while time.time() - t < timeout:
        d = os.read(fd, 65536)
        if d:
            buf += d
            if marker in buf:
                return buf, True
    return buf, False


def cmd(line, marker=b">: ", timeout=10):
    os.write(fd, line.encode() + b"\r")
    return read_until(marker, timeout)


read_until(b">: ", 3)  # banner
cmd("")
data = random.Random(1).randbytes(KB * 1024)
md5 = hashlib.md5(data).hexdigest()

cmd(f"storage remove {PATH}")
out, ok = cmd(f"storage write_chunk {PATH} {len(data)}", b"Ready", 10)
if not ok:
    print("Flipper did not answer Ready:", out[-200:])
    sys.exit(1)
t0 = time.time()
off = 0
while off < len(data):
    off += os.write(fd, data[off:off + 4096])
termios.tcdrain(fd)
out, ok = read_until(b">: ", 120)
t_out = time.time() - t0
print(f"PC -> Flipper: {len(data)} bytes in {t_out:.2f} s = {len(data) / t_out / 1024:.1f} KB/s" +
      ("" if ok else " (no prompt after the write!)"))

out, ok = cmd(f"storage md5 {PATH}")
got = out.decode("utf-8", "replace")
print("md5 matches" if md5 in got else f"md5 MISMATCH: expected {md5}, got {got[-120:]!r}")

t0 = time.time()
out, ok = cmd(f"storage read {PATH}", b">: ", 120)
t_in = time.time() - t0
body = out
i = body.find(b"Size: ")
if i >= 0:
    j = body.find(b"\r\n", i)
    body = body[j + 2:]
body = body[:len(data)]
print(f"Flipper -> PC: {len(out)} bytes in {t_in:.2f} s = {len(out) / t_in / 1024:.1f} KB/s, " +
      ("data matches" if body == data else f"data MISMATCH (received {len(body)} bytes)"))
cmd(f"storage remove {PATH}")
os.close(fd)
