#!/usr/bin/env python3
"""
entune_encode.py - Encoder/decoder for the Toyota 4Runner Entune "decode" tool.

The QNX binary 'decode' (reverse-engineered) reads its input byte-by-byte and
writes the bitwise complement (~byte, i.e. 0xFF ^ byte) of each byte to the
output. Because ~ is an involution (~(~x) == x), encoding and decoding are the
same operation.

Usage:
    python3 entune_encode.py IN_FILE OUT_FILE

The on-device flow is:
    decode /fs/U0/HfofshbSnnk.ti /tmp/GenericTool.sh
So to produce a .ti file that decode turns into a plaintext script, run:
    python3 entune_encode.py GenericTool.sh HfofshbSnnk.ti
"""

import sys


def transform(data: bytes) -> bytes:
    """Bitwise complement of every byte. Symmetric: transform(transform(d)) == d."""
    return bytes(b ^ 0xFF for b in data)


def main() -> int:
    if len(sys.argv) != 3:
        print(__doc__)
        return 1
    in_path, out_path = sys.argv[1], sys.argv[2]
    with open(in_path, "rb") as f:
        data = f.read()
    with open(out_path, "wb") as f:
        f.write(transform(data))
    print(f"wrote {len(data)} bytes -> {out_path}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
