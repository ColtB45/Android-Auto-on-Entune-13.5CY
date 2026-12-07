# QNX UART Execution & Transfer (`uart_exec.py`)

Runs shell commands and transfers files to the QNX 6.5 target (`115200 8N1` on `/dev/ser3`) via `uart-pi`'s `tmux` serial pane.

## Commands
* **Run command:** `/home/user/bin/uart_exec.py "<cmd>"`
* **Read console log:** `/home/user/bin/uart_exec.py --tail 80`
* **Flags:** `--timeout <sec>` (default `15`), `--tail <N>`, `--no-sentinel` (for `shutdown`/reboot).

## File Transfer (`b64recv`)
Piped `stdin` is automatically Base64-encoded and terminated with `EOF` once `/fs/U0/b64recv` prints `READY:`. Throughput is ~8.5 KB/s (~12s per 100 KB).
```bash
/home/user/bin/uart_exec.py --timeout 30 "/fs/U0/b64recv /tmp/out_file 755" < local_file
