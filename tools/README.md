# QNX UART Execution & File Transfer (`uart_exec.py` + `b64recv`)

Execute shell commands and transfer compressed files to the TI DRA74x QNX 6.5.0 target (`/dev/ser3` @ `115200 8N1`) through `uart-pi`'s `tmux` serial pane.

---

## 1. Quick Usage

### Run a Shell Command
```bash
tools/uart_exec.py "<cmd>"
```
* Uses a unique `echo` sentinel so interleaved console logs do not break completion detection.
* Pass `--no-sentinel` when running `shutdown` or reboot commands.

### Read Console Log Output
```bash
tools/uart_exec.py --tail 80
```

### Transfer a File (`uart_exec.py` + `b64recv`)
```bash
tools/uart_exec.py --timeout 30 "/map/b64recv /map/out_file 755" < local_file
```
* **Automatic Compression:** `uart_exec.py` compresses piped `stdin` with `zlib` (level 9) and wraps it in an 8-byte `B64Z` header (`"B64Z"` + big-endian uncompressed `uint32` size) whenever compression reduces payload size, then Base64-encodes (76-char lines) and appends `EOF` once `b64recv` prints `READY:`.
* **Timeout Sizing:** Scale `--timeout` to `compressed_kb / 6 + 10` (~8.5 KB/s effective Base64 UART throughput).
* **Permissions:** The optional `[mode_octal]` argument sets file permissions (defaults to `0644`).

### Flags Reference (`uart_exec.py`)
| Flag | Default | Description |
| :--- | :--- | :--- |
| `--timeout <sec>` | `15.0` | Seconds to wait for `READY:` and command completion. |
| `--tail <N>` | `0` | Read last `N` lines from the Pi console log (`/tmp/uart.log`) (when no command is given) or trim command output. |
| `--no-sentinel` | off | Wait for `# ` shell prompt instead of appending `; echo <nonce>` (use for `shutdown`). |

---

## 2. Integrity Verification

`b64recv` validates Base64 framing/padding, verifies the **Adler-32** checksum and uncompressed byte length of `B64Z` streams, unlinks the destination file on any error (exiting `1`), and prints the uncompressed IEEE **CRC-32** on success:

```text
OK: 12480 bytes -> /map/out_file (crc32=0x8a4f21c3, zlib 6120B)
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

Install onto persistent storage (`/map/` is the eMMC partition `/dev/sd1t12` and survives reboots):
```bash
tools/uart_exec.py --timeout 30 "/map/b64recv /map/b64recv.new 755 && mv /map/b64recv.new /map/b64recv" < b64recv
```

---

## 4. Panel Touch (ACUA `0x210`)

The 13.5CY digitizer is not exposed through QNX Screen.  `vehicle.exe`
reads it and broadcasts a `0x210` message to every ACUA node that registered
with `Sw_Manager_registerListener_Touch()`.  These tools subscribe to that
broadcast.

| Tool | Purpose |
| :--- | :--- |
| `acua_gotfix.c/.h` | Repairs `libacua.so`'s PLT after `dlopen()`.  The QNX 6.5 loader leaves every `R_ARM_JUMP_SLOT` pointing at the resolver trampoline, so the first PLT call jumps to 0.  Each slot is resolved with `dlsym()` and written straight into the GOT. |
| `acua_gotfix_table.c` | Generated slot table (1485 entries).  Regenerate with `scripts/gen-acua-gotfix.py <libacua.so>`. |
| `acua_touchlisten.c` | Text listener.  Prints every `0x210` with its 16-byte payload and decoded coordinates. |
| `touch_diag.c` | Fullscreen on-screen diagnostic.  Draws a crosshair, a fading trail and a translucent status panel over the whole 800x480 panel, decodes the nine physical buttons, and can take the panel away from the stock UI. |
| `key_probe.c` | Discovery probe for the physical buttons.  Registers group `0x80000041` (and optionally `0x80000042`), prints every message with its decoded bit indices, and can `--dump` or `--purge` `vehicle.exe`'s listener table. |
| `memread.c` | Read-only `/proc/<pid>/as` reader with hex-pattern scan, for inspecting a live process without ptrace. |
| `shm_dump.c` | Decodes `/tmp/SHM/TTBL` (ACUA pno to pid map). |

### Bootstrap

`libacua.so` is `dlopen()`ed, so the caller must do four things before any
ACUA call works:

```c
dlopen("/fs/sd0/libcpp.so.4", RTLD_NOW | RTLD_GLOBAL);
H = dlopen("/fs/sd0/libacua.so", RTLD_NOW | RTLD_GLOBAL);
base = (unsigned)dlsym(H, "_sys_GetPno") - 0x6a584;
acua_gotfix_apply(H, base);

_sys_SetupMM21API();
_sys_SetThreadInfo(pno, getpid(), pthread_self(), 0);
ArtMsg_RegisterNode_mm21(pno, getpid(), pthread_self());
```

`ArtMsg_RegisterNode_mm21()` is the step that is easy to miss: the
Sw_Manager listener table and the ArtMsg node table are separate, and
without a node every `_sys_SndMsg`/`_sys_RcvMsg` returns `-3`.

Registration and receive must happen on the **same thread**, because
`_sys_GetPno()` caches the pno in a pthread-specific key.

### Payload

```
pay[0]      = 0x10        record length
pay[4]      = state       1 = move, 2 = press, 4 = release
pay[5]      = flags       always 0 so far
pay[8..9]   = X           little endian, already scaled to 0..799
pay[10..11] = Y           little endian, already scaled to 0..479
pay[14..15] = 0x01df      constant
```

### Physical buttons (ACUA `0x211`)

The nine buttons around the screen are a second broadcast, on group
`0x80000041` ("Key"), command `0x211`.  The payload is a 64-bit
little-endian bitmask at offset 4; a press sets one bit and the release is
the same message with an all-zero mask.

```
pay[0..3]  = 0x0000000C          record length
pay[4..11] = key bitmask, LE64   bit n = 1 << n
```

| Bit | Control |
| ---: | :--- |
| 8 | SEEK ▲ |
| 9 | PHONE |
| 10 | AUDIO |
| 11 | EJECT |
| 22 | POWER/VOL knob press |
| 23 | TRACK ▼ |
| 31 | TUNE knob press |
| 35 | HOME |
| 36 | APPS |

`touch_diag` registers this group alongside touch and shows the last
button on the panel as `KEY <NAME>`, amber while held.  `-v` prints each
press and release; `-k` disables the button listener.

Two things differ from touch:

* **Key listeners cannot be unregistered.**  `vehicle.exe`'s op-2 handler
  only removes group-`0x80000040` entries and answers `0xfffffffc` for
  anything else, so the entry survives the process.  Registration is
  therefore idempotent: the live table is read first and an existing
  `(pno, 0x80000041)` entry is reused instead of appended.
* **Knob rotation is not in the stream.**  `vehicle.exe` broadcasts only
  groups `0x40`, `0x41` and `0x42`, and no other process publishes a
  `0x8000xxxx` group, so rotation is routed point-to-point and a group
  listener never sees it.  Only presses are visible.

### Build

```bash
source env.sh
cd Android-Auto-on-Entune-13.5CY
ntoarmv7-gcc -O2 -mfpu=neon -mfloat-abi=softfp -include stddef.h \
    -I src/aa-app/include -I tools \
    tools/touch_diag.c tools/acua_gotfix.c tools/acua_gotfix_table.c \
    -o ../build/tools/touch_diag -L../build/sysroot/lib -lscreen -lsocket
```

`-L../build/sysroot/lib` supplies the `libscreen.so` link stub; the target
resolves it against `/usr/lib/libscreen.so.1` at run time.  `-mfpu=neon` is
required: the background fill uses `vst1.32`, which is about 28% faster than
a 32-bit word store on this hardware.

### Run

```bash
./touch_diag 120 0x7f02          # 2 minutes, default node, takeover
./touch_diag 120 -N               # overlay only, stock UI keeps touch
./acua_touchlisten 60 0x7f02      # text only
```

Both unregister their touch listener cleanly on timeout, `SIGINT` or
`SIGTERM`.  A `-5` from `Sw_Manager_registerListener_Touch()` means
`vehicle.exe`'s 30-entry table is full; the tools report it and stop rather
than looping.  The key listener is deliberately left in place, because it
cannot be removed; the next run reuses it.

`touch_diag` also takes options:

| Option | Effect |
| :--- | :--- |
| `-t`, `--takeover` | Snapshot `vehicle.exe`'s listener table to `/tmp/touch_regs.bak`, unregister every other group-`0x80000040` subscriber, then register ours.  Everything removed is registered again on exit.  **This is the default.** |
| `-N`, `--no-takeover` | Leave the native listeners alone; overlay only. |
| `-r`, `--restore` | Do not run: put back any touch listener missing from the live table, using the snapshot.  Idempotent, so it is safe after a crash or `SIGKILL`. |
| `-T`, `--regtest` | Snapshot, unregister, restore, then diff the table against the snapshot.  Proves the restore path without running the overlay. |
| `--only <pno>` | With `--regtest`, restrict the unregister step to one node. |
| `-v`, `--verbose` | Print every PRESS/MOVE/RELEASE and KEY line.  Off by default. |
| `-q`, `--quiet` | Force the per-message line off. |
| `-k`, `--no-keys` | Do not listen for the physical buttons. |
| `-n`, `--no-screen` | Headless: no window, no buffers, no rendering. |
| `-b`, `--block` | Blocking receive plus a 250 ms tick instead of polling.  Lowest idle CPU. |
| `--poll <us>` | Poll interval in microseconds, default 5000. |
| `-h`, `--help` | Print the full option list. |

```bash
./touch_diag 300 -b                      # takeover, block mode, 5 minutes
./touch_diag 120 -N                     # overlay only
./touch_diag --regtest --only 0x0444     # restore self-test, one node
./touch_diag --restore                   # recover after a crash
```

To stop it early, tap the far left edge and the far right edge alternately
six times inside two seconds (L R L R L R); any other tap restarts the
count.  `Ctrl-C` and `SIGTERM` also work.

### Note on input pass-through

The `0x210` broadcast is a **fan-out**: `vehicle.exe` sends an identical copy
to every registered node, and no subscriber can consume or suppress a
message for the others.  A diagnostic listener therefore does not stop the
stock UI from reacting to the same touch.  `--takeover` is the answer: it
removes the other subscribers instead of adding one of our own.

### Takeover details

`vehicle.exe` keeps a 30-entry listener table at `0x14a7a8` (count at
`0x14a7a4`, stride `0x18`).  Only two processes subscribe to touch:

| pno | process | entries |
| :--- | :--- | :--- |
| `0x01f0` | `kingdom.exe` | one local (`+0x10 = 1`) and one normal (`+0x10 = 0`, 50 ms, 800x480) |
| `0x0444` | `naviproxy.exe` | one normal (20 ms, 800x480) |

`Sw_Manager_DeliveryEntry(pno, 0x80000040, 2, ...)` removes **all**
group-`0x80000040` entries for a pno and leaves its other groups
(`0x80000041`, `0x80000042`) alone, because the unregister path matches on
pno *and* group.

Restoring needs the right API per entry, since the two registration paths
differ in the `+0x10` byte:

| cmd | handler | `+0x10` | interval/res |
| :--- | :--- | :--- | :--- |
| `0x104` | `FUN_001247e4` | `0` | kept |
| `0x106` | `FUN_00124614` | `1` | forced to 0 |

So `--takeover` calls `_Z24Sw_Manager_DeliveryEntrytjhhttt` for normal
entries and `Sw_Manager_DeliveryEntry_Local` for local ones.  Using the
normal call for kingdom's local entry would silently turn it into a second
`0x210` subscriber.  A `--regtest` run reports `0 field difference(s)`.

The snapshot lives in `/tmp` on purpose: it only has to survive the process,
and a reboot rebuilds the table from scratch anyway.  Restored entries append
to the end of the table, so their index and the order of the group chain can
change; nothing in the dispatch path depends on either.
