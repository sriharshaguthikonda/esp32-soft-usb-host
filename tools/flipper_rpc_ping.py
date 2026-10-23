#!/usr/bin/env python3
"""Loopback through the Flipper Zero RPC without the filesystem: PingRequest{data} -> PingResponse{data}.
Data goes PC -> Flipper -> PC over CDC, the SD card is not involved.
   python3 tools/flipper_rpc_ping.py [runs] [KB per run] [bytes per ping] [in flight]"""
import glob
import os
import random
import select
import sys
import termios
import time

RUNS = int(sys.argv[1]) if len(sys.argv) > 1 else 5
KB = int(sys.argv[2]) if len(sys.argv) > 2 else 64
CHUNK = int(sys.argv[3]) if len(sys.argv) > 3 else 512
WINDOW = int(sys.argv[4]) if len(sys.argv) > 4 else 4

dev = sorted(glob.glob("/dev/ttyACM*"))[-1]
fd = os.open(dev, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
a = termios.tcgetattr(fd)
a[0] = a[1] = a[3] = 0
termios.tcsetattr(fd, termios.TCSANOW, a)


def varint(n):
    out = bytearray()
    while True:
        b = n & 0x7F
        n >>= 7
        if n:
            out.append(b | 0x80)
        else:
            out.append(b)
            return bytes(out)


def ping_msg(cid, data):
    req = b"\x0a" + varint(len(data)) + data                 # PingRequest.data = 1
    main = b"\x08" + varint(cid) + b"\x2a" + varint(len(req)) + req  # command_id = 1, system_ping_request = 5
    return varint(len(main)) + main


buf = bytearray()


def read_some(timeout):
    r, _, _ = select.select([fd], [], [], timeout)
    if r:
        try:
            buf.extend(os.read(fd, 65536))
        except BlockingIOError:
            pass


def get_varint(b, i):
    v = s = 0
    while True:
        if i >= len(b):
            return None, i
        c = b[i]
        i += 1
        v |= (c & 0x7F) << s
        s += 7
        if not c & 0x80:
            return v, i


def next_msg(timeout):
    """Return (command_id, data from PingResponse) or None on timeout."""
    t = time.time()
    while True:
        n, i = get_varint(buf, 0)
        if n is not None and i + n <= len(buf):
            m = bytes(buf[i:i + n])
            del buf[:i + n]
            cid, data, j = 0, None, 0
            while j < len(m):
                tag, j = get_varint(m, j)
                f, wt = tag >> 3, tag & 7
                if wt == 0:
                    v, j = get_varint(m, j)
                    if f == 1:
                        cid = v
                elif wt == 2:
                    ln, j = get_varint(m, j)
                    body = m[j:j + ln]
                    j += ln
                    if f == 6:  # system_ping_response
                        _, k = get_varint(body, 0)
                        ln2, k = get_varint(body, k)
                        data = body[k:k + ln2]
                else:
                    break
            return cid, data
        left = timeout - (time.time() - t)
        if left <= 0:
            return None
        read_some(left)


# CLI -> RPC
os.write(fd, b"\r")
time.sleep(0.3)
read_some(0.3)
os.write(fd, b"start_rpc_session\r")
time.sleep(0.5)
read_some(0.3)
buf.clear()

rng = random.Random(3)
cid = 1
for run in range(RUNS):
    total = KB * 1024
    sent = got = 0
    outstanding = {}
    bad = 0
    t0 = time.time()
    stalls = []
    last = t0
    while got < total:
        while sent < total and len(outstanding) < WINDOW:
            data = rng.randbytes(min(CHUNK, total - sent))
            os.write(fd, ping_msg(cid, data))
            outstanding[cid] = data
            cid += 1
            sent += len(data)
        r = next_msg(5)
        if r is None:
            print(f"run {run + 1}: no reply for 5 s (sent {sent}, received {got})")
            sys.exit(1)
        rcid, data = r
        exp = outstanding.pop(rcid, None)
        if exp is None or data != exp:
            bad += 1
        got += len(data or b"")
        now = time.time()
        if now - last > 0.05:
            stalls.append(round((now - last) * 1000))
        last = now
    dt = time.time() - t0
    print(f"run {run + 1}: {total} bytes round trip in {dt:.2f} s = {total / dt / 1024:.1f} KB/s each way,"
          f" mismatches {bad}, stalls > 50 ms: {stalls[:10]}{'...' if len(stalls) > 10 else ''}")

os.write(fd, varint(4) + b"\x08" + varint(cid) + b"\x9a\x01\x00")  # stop_session = 19
time.sleep(0.3)
os.close(fd)
