#!/usr/bin/env python3
"""Run a command or transfer a file to the QNX target via the tmux serial pane on uart-pi."""
import argparse
import base64
import re
import shlex
import struct
import subprocess
import sys
import time
import uuid
import zlib

ANSI_RE = re.compile(r"\x1b\[[0-9;]*[A-Za-z]")
PI = "uart-pi"
LOG = "/tmp/uart.log"
SERIAL_PROCS = ("picocom", "minicom", "screen", "cu", "tio")
CHUNK_BYTES = 4096

REMOTE_CHUNK_PASTER = (
    "import subprocess, sys, time\n"
    "data = sys.stdin.buffer.read()\n"
    "t, b = sys.argv[1], sys.argv[2]\n"
    "pos, n = 0, len(data)\n"
    "while pos < n:\n"
    f"    end = min(pos + {CHUNK_BYTES}, n)\n"
    "    if end < n:\n"
    "        nl = data.rfind(b'\\n', pos, end)\n"
    "        if nl >= pos:\n"
    "            end = nl + 1\n"
    "    chunk = data[pos:end]\n"
    "    subprocess.run(['tmux', 'load-buffer', '-b', b, '-'], input=chunk, check=True)\n"
    "    subprocess.run(['tmux', 'paste-buffer', '-d', '-b', b, '-t', t], check=True)\n"
    "    pos = end\n"
    "    if pos < n:\n"
    "        time.sleep(len(chunk) / 11520.0 + 0.015)\n"
)


def ssh_run(remote_cmd: str) -> str:
    res = subprocess.run(
        ["ssh", PI, remote_cmd],
        capture_output=True,
        text=True,
        errors="replace",
        check=True,
    )
    return res.stdout


def clean_output(raw: str) -> str:
    text = re.sub(r"\r+\n", "\n", raw).replace("\r", "\n")
    return ANSI_RE.sub("", text)


def log_size() -> int:
    return int(ssh_run(f"wc -c < {LOG}").strip() or "0")


def resolve_tmux_target() -> str:
    out = ssh_run(
        "tmux list-panes -a -F '#{session_name}:#{window_index}.#{pane_index}\t#{pane_current_command}'"
    )
    panes = [ln.split("\t", 1) for ln in out.splitlines() if "\t" in ln]
    if not panes:
        raise RuntimeError("No active tmux panes found on uart-pi")
    for target, cmd in panes:
        if cmd.strip() in SERIAL_PROCS:
            return target
    return panes[0][0]


def send_bytes(data: bytes, tmux_target: str, buf_name: str) -> None:
    q_target = shlex.quote(tmux_target)
    q_buf = shlex.quote(buf_name)
    if len(data) <= CHUNK_BYTES:
        remote = f"tmux load-buffer -b {q_buf} - && tmux paste-buffer -d -b {q_buf} -t {q_target}"
    else:
        remote = f"python3 -c {shlex.quote(REMOTE_CHUNK_PASTER)} {q_target} {q_buf}"
    subprocess.run(["ssh", PI, remote], input=data, check=True)


def main() -> int:
    ap = argparse.ArgumentParser(description="Execute or transfer files to QNX UART via tmux")
    ap.add_argument("cmd", nargs="?", help="Command to send to QNX UART shell")
    ap.add_argument("--timeout", type=float, default=15.0, help="Seconds to wait for completion")
    ap.add_argument("--tail", type=int, default=0, help="Read last N lines")
    ap.add_argument("--no-sentinel", action="store_true", help="Wait for '#' prompt instead of sentinel")
    args = ap.parse_args()

    if not args.cmd:
        lines = args.tail if args.tail > 0 else 80
        sys.stdout.write(clean_output(ssh_run(f"tail -n {lines} {LOG}")))
        return 0

    stdin_payload = None
    if not sys.stdin.isatty():
        raw_in = sys.stdin.buffer.read()
        if raw_in:
            comp = zlib.compress(raw_in, level=9)
            if len(comp) + 8 < len(raw_in):
                framed = b"B64Z" + struct.pack(">I", len(raw_in)) + comp
            else:
                framed = raw_in
            stdin_payload = base64.encodebytes(framed) + b"EOF\n"

    tmux_target = resolve_tmux_target()

    nonce = "D" + uuid.uuid4().hex[:10]
    buf_name = f"uart_exec_{nonce}"
    stripped = args.cmd.rstrip()
    if args.no_sentinel:
        payload = b"\x15" + stripped.encode() + b"\r"
        marker = None
    else:
        sep = " " if stripped.endswith(("&", ";")) else "; "
        payload = b"\x15" + stripped.encode() + f"{sep}echo {nonce}\r".encode()
        marker = nonce

    marker_re = re.compile(rf"{marker}[^\n]*\n([\s\S]*?){marker}\n") if marker else None

    start = log_size()
    send_bytes(payload, tmux_target, buf_name)

    deadline = time.monotonic() + args.timeout
    captured = ""

    if stdin_payload is not None:
        while time.monotonic() < deadline:
            time.sleep(0.15)
            captured = clean_output(ssh_run(f"tail -c +{start + 1} {LOG}"))
            if "READY:" in captured:
                send_bytes(stdin_payload, tmux_target, buf_name)
                break
            if marker_re and marker_re.search(captured):
                break
        else:
            sys.stdout.write(captured)
            sys.stderr.write(f"\n[uart_exec] Timed out waiting for READY after {args.timeout}s\n")
            return 124

    while time.monotonic() < deadline:
        time.sleep(0.25)
        captured = clean_output(ssh_run(f"tail -c +{start + 1} {LOG}"))
        if marker_re:
            m = marker_re.search(captured)
            if m:
                captured = m.group(1)
                break
        elif re.search(r"(?:^|\n)#\s*$", captured):
            break
    else:
        sys.stdout.write(captured)
        sys.stderr.write(f"\n[uart_exec] Timed out after {args.timeout}s\n")
        return 124

    if args.tail > 0:
        lines = captured.splitlines(keepends=True)
        captured = "".join(lines[-args.tail:])

    sys.stdout.write(captured)
    return 0


if __name__ == "__main__":
    sys.exit(main())
