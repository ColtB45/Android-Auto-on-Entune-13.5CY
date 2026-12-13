#!/usr/bin/env python3
"""Pull a file from the QNX target using /map/b64send.

Runs `/map/b64send <remote>` on the target through tools/uart_exec.py,
collects the base64 payload from the serial log, then reverses the
B64Z framing (zlib deflate) and writes the result to <local>.
"""
import argparse
import base64
import os
import re
import struct
import subprocess
import sys
import zlib

HERE = os.path.dirname(os.path.abspath(__file__))
UART = os.path.join(HERE, "uart_exec.py")


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("remote")
    ap.add_argument("local")
    ap.add_argument("--timeout", type=float, default=180.0)
    args = ap.parse_args()

    proc = subprocess.run(
        [sys.executable, UART, f"/map/b64send {args.remote}", "--timeout",
         str(args.timeout)],
        capture_output=True, text=True, errors="replace",
    )
    out = proc.stdout
    if "B64END" not in out:
        sys.stderr.write(out[-2000:])
        sys.stderr.write("\n[b64pull] payload did not complete\n")
        return 1

    body = out.split("B64END", 1)[0]
    # Keep only base64 characters; the console interleaves prompts/log noise.
    body = re.sub(r"[^A-Za-z0-9+/=]", "", body)
    frame = base64.b64decode(body)
    if frame[:4] != b"B64Z":
        sys.stderr.write("[b64pull] bad magic %r\n" % frame[:4])
        return 1
    raw_len = struct.unpack(">I", frame[4:8])[0]
    raw = zlib.decompress(frame[8:])
    if len(raw) != raw_len:
        sys.stderr.write("[b64pull] length mismatch %d != %d\n" % (len(raw), raw_len))
        return 1
    with open(args.local, "wb") as f:
        f.write(raw)
    print(f"[b64pull] {args.remote} -> {args.local} ({len(raw)} bytes)")
    return 0


if __name__ == "__main__":
    sys.exit(main())