# CAN traffic generator (NUCLEO-G491RE)

Test tool for the CAN-USB reader: one command in, many numbered CAN frames out. It only sends.

## Commands

Serial port (ST-LINK COM port), 115200 baud, each line ends with Enter.

| Command | Meaning |
|---|---|
| `1O` / `1C` | open / close CAN1 |
| `1G<type><id><dlc><count><rate>` | start: `count` and `rate` are 8 hex digits, count 0 = endless, rate 0 = max |
| `1G` | stop |
| `1E` | bus status, counters, generator status |
| `1t1232AABB` | send a single frame |

Example: `1Gt123800002710000003E8` = ID 123, 8 bytes, 10,000 frames, 1000 per second.
When it ends: `# GEN 1 state=DONE sent=10000 t_start=... t_end=...`

Full command list: [docs/protocol.md](../../docs/protocol.md) (generator: section 9).

## How it works

- Data bytes 0–3 = sequence number (0, 1, 2, …), the other bytes = their own position (`04 05 06 …`).
  The receiver can see every lost or damaged frame.
- The main loop calls `gen_poll()` all the time. If the next frame is due (`start + i / rate`) and the
  3-frame hardware TX FIFO has room, the frame is queued. If the bus is too slow, it sends at bus speed.
- `DONE` is reported only when the last frame has really been sent.
- Without a receiver (no ACK) frames are repeated until `1G`.
- The green LED is on while generating.

## Code (`Core/Src`)

| File | Job | Main functions |
|---|---|---|
| `gen.c` | decides what to send and when | `gen_start`, `gen_poll`, `gen_stop`, `gen_get_status` |
| `can_tx.c` | CAN hardware | `can_tx_open`, `can_tx_close`, `can_tx_send`, `can_tx_pending`, `can_tx_drop_pending` |
| `uart_io.c` | text to and from the PC | `uart_io_getline`, `uart_io_write`, `uart_io_flush` |
| `app.c` | runs the commands, main loop | `app_init`, `app_poll` |
| `../common/protocol.c` | text ↔ commands, shared with the reader | `protocol_parse_line`, `protocol_format_...` |

## Build

`cmake --preset Release`, then `cmake --build build/Release`

Only CAN1 (PB8 / PB9) has a transceiver connected: do not open CAN2.
