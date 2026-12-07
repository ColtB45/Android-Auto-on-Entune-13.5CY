#!/usr/bin/env python3
"""Run a command or transfer a file to the QNX target via the tmux serial pane on uart-pi."""
import argparse
import base64
import re
import shlex
import subprocess
import sys
import time
import uuid

ANSI_RE = re.compile(r"\x1b\[[0-9;]*[A-Za-z]")
PI = "uart-pi"
LOG = "/tmp/uart.log"
SERIAL_PROCS = ("picocom", "minicom", "screen", "cu", "tio")
CHUNK_BYTES = 2048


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


def send_bytes(data: bytes, tmux_target: str) -> None:
    q_target = shlex.quote(tmux_target)
    remote = f"tmux load-buffer -b uart_exec - && tmux paste-buffer -d -b uart_exec -t {q_target}"

    if len(data) <= CHUNK_BYTES:
        subprocess.run(["ssh", PI, remote], input=data, check=True)
        return

    pos = 0
    total = len(data)
    while pos < total:
        end = min(pos + CHUNK_BYTES, total)
        if end < total:
            nl = data.rfind(b"\n", pos, end)
            if nl != -1 and nl >= pos:
                end = nl + 1
        subprocess.run(["ssh", PI, remote], input=data[pos:end], check=True)
        pos = end
        if pos < total:
            time.sleep(0.05)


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
            stdin_payload = base64.encodebytes(raw_in) + b"EOF\n"

    tmux_target = resolve_tmux_target()

    nonce = "D" + uuid.uuid4().hex[:10]
    if args.no_sentinel:
        payload = b"\x15" + args.cmd.encode() + b"\r"
        marker = None
    else:
        payload = b"\x15" + args.cmd.encode() + f"; echo {nonce}\r".encode()
        marker = nonce

    marker_re = re.compile(rf"{marker}[^\n]*\n([\s\S]*?){marker}\n") if marker else None

    start = log_size()
    send_bytes(payload, tmux_target)

    deadline = time.monotonic() + args.timeout
    captured = ""

    if stdin_payload is not None:
        while time.monotonic() < deadline:
            time.sleep(0.15)
            captured = clean_output(ssh_run(f"tail -c +{start + 1} {LOG}"))
            if "READY:" in captured:
                send_bytes(stdin_payload, tmux_target)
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
