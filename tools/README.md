# QNX UART Execution & File Transfer (`uart_exec.py` + `b64recv`)

Execute shell commands and transfer compressed files to the TI DRA74x QNX 6.5.0 target (`/dev/ser3` @ `115200 8N1`) through `uart-pi`'s `tmux` serial pane.

---

## 1. Quick Usage

### Run a Shell Command
```bash
/home/user/bin/uart_exec.py "<cmd>"
```
* Uses a unique `echo` sentinel so interleaved console logs do not break completion detection.
* Pass `--no-sentinel` when running `shutdown` or reboot commands.

### Read Console Log Output
```bash
/home/user/bin/uart_exec.py --tail 80
```

### Transfer a File (`uart_exec.py` + `b64recv`)
```bash
/home/user/bin/uart_exec.py --timeout 30 "/fs/U0/b64recv /fs/U0/out_file 755" < local_file
```
* **Automatic Compression:** `uart_exec.py` compresses piped `stdin` with `zlib` (level 9) and wraps it in an 8-byte `B64Z` header (`"B64Z"` + big-endian uncompressed `uint32` size) whenever compression reduces payload size, then Base64-encodes (76-char lines) and appends `EOF` once `b64recv` prints `READY:`.
* **Timeout Sizing:** Scale `--timeout` to `compressed_kb / 6 + 10` (~8.5 KB/s effective Base64 UART throughput).
* **Permissions:** The optional `[mode_octal]` argument sets file permissions (defaults to `0644`).

### Flags Reference (`uart_exec.py`)
| Flag | Default | Description |
| :--- | :--- | :--- |
| `--timeout <sec>` | `15.0` | Seconds to wait for `READY:` and command completion. |
| `--tail <N>` | `0` | Read last `N` lines from `/fs/U0/uart.log` (when no command is given) or trim command output. |
| `--no-sentinel` | off | Wait for `# ` shell prompt instead of appending `; echo <nonce>` (use for `shutdown`). |

---

## 2. Integrity Verification

`b64recv` validates Base64 framing/padding, verifies the **Adler-32** checksum and uncompressed byte length of `B64Z` streams, unlinks the destination file on any error (exiting `1`), and prints the uncompressed IEEE **CRC-32** on success:

```text
OK: 12480 bytes -> /fs/U0/out_file (crc32=0x8a4f21c3, zlib 6120B)
```

Verify locally before executing:
```bash
python3 -c 'import sys,zlib; d=open(sys.argv[1],"rb").read(); print(len(d), hex(zlib.crc32(d)&0xffffffff))' local_file
```

---

## 3. Building & Bootstrapping `b64recv`

`b64recv.c` is self-contained (includes an embedded RFC 1950/1951 `zlib` inflater and requires no external `-lz` runtime library on QNX) and compiles cleanly under QNX SDP 6.5.0 GCC 4.4.2:

```bash
arm-unknown-nto-qnx6.5.0eabi-gcc -O2 -Wall -Wextra -s b64recv.c -o b64recv
```

Install onto persistent storage (`/fs/U0/b64recv` is not shadowed by the IFS):
```bash
/home/user/bin/uart_exec.py --timeout 30 "/fs/U0/b64recv /fs/U0/b64recv.new 755 && mv /fs/U0/b64recv.new /fs/U0/b64recv" < b64recv
```
