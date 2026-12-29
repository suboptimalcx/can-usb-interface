# CAN-USB Interface – Host Protocol

Text protocol between the PC and the board over a (virtual) COM port.
Used by the reader PCB and by the Nucleo traffic generator (same syntax, plus the generator
commands of section 9).

**Basis:** frame and command syntax follow **slcan (LAWICEL)** and its CAN FD extension
from the **CANable 2.0** firmware. **Own extensions:** channel number, µs timestamps,
ESI marker, status/error lines, reply reasons.

Origin markers used below: **[slcan]**, **[CANable 2.0]**, **[own]**.

---

## 1. Transport

- **Reader PCB:** USB CDC virtual COM port. The baud rate setting is ignored (any value works).
- **Nucleo generator:** serial port of its ST-LINK (a real UART behind it), **115200 baud, 8N1**.
- ASCII text, one message per line.
- **PC → board:** a line ends with `\r` or `\n` (or `\r\n`). Empty lines are ignored.
- **Board → PC:** every line ends with `\r\n` **[own]** (slcan uses `\r` only).
- Letters are case-sensitive. Hex digits: the board sends UPPERCASE and accepts both cases.
- Maximum line length: **160 characters** (longest real line ≈ 150). Longer input lines are
  discarded and answered with `\aSYNTAX`.

---

## 2. Line types (board → PC)

The first character tells the parser what the line is:

| First character | Line type | Section |
|---|---|---|
| `1` or `2` | received CAN frame | 3 |
| `#` | status line | 6 |
| *(empty line)* | OK reply | 5 |
| `\a` (BELL, 0x07) | error reply + reason | 5 |
| `V` | version reply | 4 |

---

## 3. Frame format

```
<ch><type><id><dlc><data><time>[E]
```

Example: `1t1238DEADBEEF001122330012D687`

| Field | Size | Meaning | Origin |
|---|---|---|---|
| `ch` | 1 char | channel: `1` = CAN1, `2` = CAN2 | [own] |
| `type` | 1 char | frame type letter (table below) | [slcan] + [CANable 2.0] |
| `id` | 3 hex (standard) / 8 hex (extended) | identifier, max `7FF` / `1FFFFFFF` | [slcan] |
| `dlc` | 1 hex | length code `0`–`F` (table below) | [slcan], 9–F [CANable 2.0] |
| `data` | 2 hex per byte | data bytes; none for remote frames | [slcan] |
| `time` | 8 hex | receive timestamp, µs since board start (TIM2, 32-bit, wraps after ~71.6 min) | [own] |
| `E` | 0/1 char | present only if the frame's ESI bit was set (sender is error-passive) | [own] |

- Frames sent **by the PC** (command, section 4) have **no** `time` and **no** `E`.
- Received frames always have `time`.
- The PC tool detects timestamp wrap-around by comparing the timestamps with the PC clock, so it also
  works after a long silence on the bus.

### Type letters
Lowercase = standard 11-bit ID, uppercase = extended 29-bit ID.

| Letter | Frame | Origin |
|---|---|---|
| `t` / `T` | classic CAN data frame | [slcan] |
| `r` / `R` | classic CAN remote frame (DLC given, no data) | [slcan] |
| `d` / `D` | CAN FD frame, **no** bit-rate switch | [CANable 2.0] |
| `b` / `B` | CAN FD frame **with** bit-rate switch (BRS) | [CANable 2.0] |

### DLC → number of data bytes

| DLC | 0–8 | 9 | A | B | C | D | E | F |
|---|---|---|---|---|---|---|---|---|
| bytes | 0–8 | 12 | 16 | 20 | 24 | 32 | 48 | 64 |

- Classic frames (`t T r R`): DLC must be `0`–`8` when sending. A received classic frame with
  DLC 9–15 is legal on the bus and means 8 bytes; it is reported with DLC `8`.
- FD frames (`d D b B`): DLC `0`–`F`. FD frames cannot be remote frames.
- This is the same code the FDCAN hardware uses, so no conversion is needed.

### Examples
```
1t1238DEADBEEF001122330012D687        CAN1, classic, ID 123, 8 bytes
2T18FF50E5401020304000F4240           CAN2, classic, extended ID 18FF50E5, 4 bytes
1r12380012D700                        CAN1, remote request, ID 123, DLC 8
2b123F<128 hex chars>0012E001         CAN2, FD + BRS, ID 123, 64 bytes
2b123F<128 hex chars>0012E3A0E        same, sender is error-passive (ESI)
```

---

## 4. Commands (PC → board)

**Per-channel commands start with the channel digit** (`1` or `2`) **[own]**, followed by a normal
slcan command. Global commands have no digit.

| Command | Meaning | Allowed when | Origin |
|---|---|---|---|
| `<ch>S<n>` | nominal (arbitration) bit rate, see table | channel closed | [slcan] |
| `<ch>Y<n>` | FD data bit rate: `Y2` = 2 Mbit/s (`Y5` = 5 Mbit/s, optional) | channel closed | [CANable 2.0] |
| `<ch>M0` / `<ch>M1` | normal mode / silent (listen-only, never sends, no ACK) | channel closed | [CANable 2.0] |
| `<ch>A1` / `<ch>A0` | automatic retransmission on / off | channel closed | [CANable 2.0] |
| `<ch>O` | open channel (join the bus) | channel closed | [slcan] |
| `<ch>C` | close channel (leave the bus) | always | [slcan] |
| `<ch><frame>` | send a frame, format of section 3 without `time`/`E`, e.g. `1t1238DEADBEEF00112233` | channel open, mode M0 | [slcan] + [CANable 2.0] |
| `<ch>E` | report bus status + counters (`# BUS` and `# STAT` lines) | always | letter from [CANable 2.0], reply [own] |
| `V` | firmware version | always | [slcan] |
| `I` | board information (`# INFO` line) | always | [own] |

### Nominal bit-rate codes (`S`)

| Code | S0 | S1 | S2 | S3 | S4 | S5 | **S6** | S7 | S8 |
|---|---|---|---|---|---|---|---|---|---|
| bit/s | 10k | 20k | 50k | 100k | 125k | 250k | **500k** | 750k | 1M |

- **Required now:** `S6` (500k) and `Y2` (2M). Others may be added later from a timing table
  (80 MHz FDCAN clock). Unsupported codes reply `\aUNSUPPORTED`.
- `S7` (750k) cannot be made exactly from 80 MHz → always `\aUNSUPPORTED`.

### Rules
- **Power-up state of each channel:** closed, `S6`, `Y2`, `M0`, `A1`. So `1O` alone is enough to start.
- Settings (`S Y M A`) can only change while the channel is **closed** (FDCAN must be stopped
  to change timing). Otherwise the reply is `\aOPEN`.
- A tool should send `1C` and `2C` first when it connects, to reach a known state.
- `V` reply: `V` followed by the version text, e.g. `V0.1.0`.

---

## 5. Replies

Every command gets exactly **one** reply line (except `E`, `I`, `V`, which reply with their
information line(s) instead of OK).

| Reply | Meaning | Origin |
|---|---|---|
| *(empty line)* `\r\n` | OK | [slcan] (`\r`) |
| `\a<REASON>` | error, e.g. `\aTX_FULL` | `\a` [slcan], reason [own] |

**Send OK means:** the frame was accepted into the transmit FIFO. It does **not** mean it was
delivered on the bus. Delivery problems (e.g. no ACK) appear in `# BUS` lines.

### Error reasons

| Reason | Meaning |
|---|---|
| `SYNTAX` | malformed line (bad hex, wrong length, line too long) |
| `UNKNOWN` | unknown command letter |
| `BAD_CH` | channel digit not `1`/`2` (or channel not present on this board) |
| `BAD_LEN` | data length does not match DLC, or classic frame with DLC > 8 |
| `BAD_ID` | ID out of range |
| `OPEN` | command needs the channel closed |
| `CLOSED` | command needs the channel open |
| `SILENT` | cannot send in silent mode (M1) |
| `UNSUPPORTED` | valid command, but the value is not supported (e.g. `S7`) |
| `TX_FULL` | transmit FIFO full (3 frames), frame not queued |
| `BUSY` | a generation is running on this channel, or an old frame blocks its start (Nucleo only, section 9) |
| `HW_FAIL` | the FDCAN hardware refused to start/configure the channel |

---

## 6. Status lines (board → PC) [own]

Format: `# <TYPE> [<ch>] <key>=<value> ...`
Values contain no spaces. Parse by splitting on spaces, then `key=value`.

### `# INFO`
```
# INFO name=CAN-USB-Interface fw=0.1.0 ch=2
```
Sent on `I` and, on the reader PCB, when a program opens the COM port (DTR goes high).
The Nucleo's UART has no DTR signal, so it sends this line only on `I`.

### `# BUS`
```
# BUS 1 state=BUSOFF tec=255 rec=0 lec=ACK
```
- `state`: `ACTIVE`, `WARNING` (TEC or REC ≥ 96), `PASSIVE` (TEC or REC ≥ 128), `BUSOFF` (TEC ≥ 256,
  controller off), `CLOSED`
- `tec` / `rec`: transmit / receive error counters (see *Error counters* below)
- `lec`: last error: `NONE`, `STUFF`, `FORM`, `ACK`, `BIT0`, `BIT1`, `CRC`. The hardware has
  separate fields for the nominal phase and the FD data phase; if the data-phase field holds an
  error, that one is reported. Reset to `NONE` when the channel is opened.
- Sent when the state changes, and on `<ch>E`.
- Bus-off recovery is automatic: the board restarts the controller; the next state change is reported.

#### Error counters
- Counted by the FDCAN hardware, with the rules of the CAN standard:
  - failed send: TEC +8, successful send: TEC −1
  - receive error: REC +1 (+8 in some cases), successful receive: REC −1
- Error counters are **kept across close/open** (`<ch>C` / `<ch>O` does not reset them). The FDCAN
  cannot clear them on its own, and the chip's FDCAN reset would reset **both** channels at once.
  They return to 0 only on a board reset or after a bus-off recovery.
- So right after `<ch>O` the state can still be `WARNING` or `PASSIVE` because of errors from
  before. It returns to `ACTIVE` as frames succeed.
- **No ACK** (the board is alone on the bus, or every other node is offline or listen-only): each
  attempt adds 8 to TEC until 128 (`PASSIVE`, `lec=ACK`), then TEC **stops** – the standard does not
  count ACK errors of an error-passive sender. A lone node therefore never goes bus-off: it keeps
  retrying (with `A1`), the TX FIFO stays full and further sends reply `\aTX_FULL`. As soon as
  another node ACKs, the waiting frames go out.

### `# STAT`
```
# STAT 1 hw_lost=0 ring_drop=12 tx_full=0
```
- `hw_lost`: number of **overflow events** of the 3-frame hardware RX FIFO (at least one frame
  lost each). The hardware only sets a "message lost" flag, it cannot count frames. The exact
  number of lost frames comes from sequence-number gaps on the PC.
- `ring_drop`: frames lost because the channel's ring buffer was full
- `tx_full`: send commands rejected because the TX FIFO was full
- All counters are **totals since power-up, never reset**. A missed line loses no information;
  the PC computes differences.
- Sent **at most every 100 ms, and only if a counter changed** (avoids flooding USB during
  overload). Also sent on `<ch>E`.

### `# GEN`
Nucleo generator only, see section 9.

---

## 7. Example session

```
PC → board            board → PC                                 meaning
                      # INFO name=CAN-USB-Interface fw=0.1.0 ch=2   port opened
1C                    (empty)                                    known state
1S6                   (empty)                                    500k
1Y2                   (empty)                                    2M data
1O                    (empty)                                    CAN1 joins the bus
                      1t1238DEADBEEF001122330012D687              received frame
1t1238DEADBEEF00112233 (empty)                                   send → queued
                      # BUS 1 state=WARNING tec=96 rec=0 lec=ACK  nobody ACKs
1E                    # BUS 1 state=WARNING tec=104 rec=0 lec=ACK
                      # STAT 1 hw_lost=0 ring_drop=0 tx_full=0
1X                    \aUNKNOWN                                  bad command
1C                    (empty)
```

---

## 8. Known limitations

- Messages from the board are not acknowledged by the PC. Frames that the board has to drop are counted
  in `# STAT`. In tests with reading pauses of 50 ms or more, a few USB packets were also lost without
  being counted, probably in the Windows driver.
- Only `S6`/`Y2` are guaranteed at first.
- Frames sent by the board are not reported back (no TX timestamp). The send OK reply only means "queued".

## 9. Generator commands (Nucleo only) [own]

The Nucleo creates test traffic by itself. The PC sends **one** command, because its serial port
is far too slow to carry every frame. A correctly written `G` command sent to the reader PCB is
answered with `\aUNSUPPORTED`.

### Start: `<ch>G<type><id><dlc><count><rate>`

Example: `1Gd123F000186A0000003E8` = on CAN1, FD without BRS, ID 123, 64 bytes, 100 000 frames,
1000 frames per second.

| Field | Size | Meaning |
|---|---|---|
| `type` | 1 char | `t T d D b B` as in section 3. Remote frames (`r R`) → `\aUNSUPPORTED` |
| `id` | 3 or 8 hex | same ID for every frame, length depends on `type` (section 3) |
| `dlc` | 1 hex | at least 4 data bytes: classic `4`–`8`, FD `4`–`F` |
| `count` | 8 hex | number of frames, `00000000` = endless (until stopped) |
| `rate` | 8 hex | frames per second, `00000000` = as fast as possible |

- The channel must be open and in mode `M0`. Use `A1` (the default): with `A0` a failed frame is
  not repeated, but it is still counted in `sent`.
- Reply: OK = generation started. Errors: `SYNTAX`, `UNSUPPORTED`, `BAD_ID`, `BAD_LEN`, `CLOSED`,
  `SILENT`, `BUSY`.
- Each channel has its own generation, both can run at the same time.
- **Rate:** frame number *i* is due at `t_start + i / rate`, so rounding errors do not add up. If
  the bus cannot keep up, frames go out as fast as the bus allows; late frames are caught up, not
  skipped.
- While a generation runs, a single send (`<ch><frame>`) and a second start on the same channel
  are answered with `\aBUSY`, so nothing can mix into the numbered frames.
- A start is also answered with `\aBUSY` while an earlier single frame still waits in the TX FIFO
  (nobody sent an ACK). `<ch>G` removes it.

### Stop: `<ch>G`

- No new frames are queued. The frames already in the TX FIFO (at most 3) are still sent. If they
  cannot be sent within ~10 ms (no ACK), they are dropped: the channel restarts for a moment, its
  settings stay the same.
- Reply: OK, also if nothing was running.
- `<ch>C` also stops a running generation before it closes the channel.

### Frame content

| Byte | Value |
|---|---|
| 0–3 | sequence number 0, 1, 2, …, 32-bit, most significant byte first |
| 4 … last | the byte's own position: `04 05 06 …` (up to `3F` in a 64-byte frame) |

The third frame (number 2) with 8 bytes is `00 00 00 02 04 05 06 07`. The PC finds lost frames as
gaps in the sequence number (41, then 43 → 42 is lost) and wrong content from bytes 4 and up.

### Result: `# GEN`
```
# GEN 1 state=DONE sent=100000 t_start=5000000 t_end=105000280
```
- `state`:
  - `IDLE`: nothing generated since power-up
  - `RUNNING`: generation in progress
  - `DONE`: all `count` frames have left the TX FIFO, not just been queued
  - `STOPPED`: ended early by `<ch>G` or `<ch>C`
- `sent`: frames that really went out (dropped frames are not counted)
- `t_start`: time the first frame was queued. `t_end`: time the TX FIFO was empty after the last
  frame, or the time of the stop (`0` while running). Decimal µs of the Nucleo's own clock:
  32-bit, wraps after ~71.6 min, and **not** comparable with the reader PCB's timestamps.
- Sent automatically when a generation ends (`DONE` or `STOPPED`; after a stop command: first the
  OK, then this line). Also sent on `<ch>E`, after the `# BUS` and `# STAT` lines. The last result
  is kept until the next start.
- `hw_lost` and `ring_drop` in the Nucleo's `# STAT` line are always 0: it does not receive frames.

**No ACK** (reader unplugged, closed or silent): the first frames are retried forever and the
generation stays `RUNNING`. The PC sees `# BUS … state=PASSIVE … lec=ACK` and stops it with `<ch>G`.

### Example
```
PC → Nucleo                 Nucleo → PC                                              meaning
1O                          (empty)                                                  CAN1 joins the bus
1Gt12380000000A0000000A     (empty)                                                  10 frames, 10 per second
1Gt12380000000A0000000A     \aBUSY                                                   still running
                            # GEN 1 state=DONE sent=10 t_start=5000000 t_end=5900230  finished
1Gt1238000000000000000A     (empty)                                                  endless, 10 per second
1G                          (empty)                                                  stop
                            # GEN 1 state=STOPPED sent=42 t_start=9000000 t_end=13150000
```

---

## 10. Possible extensions

- **Hardware TX timestamps:** report each frame the board sent, with the exact time it went out
  (FDCAN TX event FIFO). Gives a complete trace including the board's own frames. Not needed for
  the planned tests, so not implemented.

---

## 11. Implementation notes (firmware)

- `protocol.c` is **pure** (no HAL): `protocol_format_frame()`, `protocol_parse_line()` → `cmd_t`,
  status-line formatters. Can be unit-tested on the PC. Shared by both boards (`firmware/common/`).
- `usb_in.c`: collect bytes until `\r`/`\n`, hand complete lines to the main loop.
- `app.c`: `switch` on the parsed command → calls `can_if_*`, writes the reply.
- `can_if.c`: open/close/set speed/send/status per channel. All per-channel state is an array of 2.
- RX letter selection: FD? → (BRS? `b` : `d`) : (RTR? `r` : `t`); uppercase if extended ID.
- Use hand-written hex/decimal printers, not `printf` (speed).
