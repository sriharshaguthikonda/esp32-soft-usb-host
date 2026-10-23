#!/usr/bin/env python3
"""Send commands to the board console and print the replies.
   python tools/console.py <ip> "st codec" "take" "st map"
A reply is considered complete once the "> " prompt has arrived followed by `idle` seconds of silence."""
import socket
import sys
import time


def run(host, cmds, idle=1.5, limit=60):
    s = socket.create_connection((host, 23), timeout=10)
    s.settimeout(0.2)

    def drain(until_prompt=True):
        buf = b""
        t0 = last = time.time()
        while time.time() - t0 < limit:
            try:
                d = s.recv(4096)
                if not d:
                    break
                buf += d
                last = time.time()
            except socket.timeout:
                pass
            if (not until_prompt or buf.rstrip().endswith(b">")) and time.time() - last > idle:
                break
        return buf.decode("utf-8", "replace")

    drain()
    for c in cmds:
        s.sendall((c + "\n").encode())
        out = drain()
        print(f"### {c}\n{out.replace(chr(13), '').rstrip().removesuffix('>').rstrip()}\n")
    s.close()


if __name__ == "__main__":
    run(sys.argv[1], sys.argv[2:])
