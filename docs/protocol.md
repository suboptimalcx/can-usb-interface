# CAN-USB Interface – Host Protocol

Text protocol between the PC and the board over the USB virtual COM port (CDC).
Used by the reader PCB (2 channels) and later by the Nucleo generator (same syntax).

**Basis:** frame and command syntax follow **slcan (LAWICEL)** and its CAN FD extension
from the **CANable 2.0** firmware. **Own extensions:** channel number, µs timestamps,
ESI marker, status/error lines, reply reasons.

Origin markers used below: **[slcan]**, **[CANable 2.0]**, **[own]**.

---

## 1. Transport

- USB CDC virtual COM port. The baud rate setting is ignored (any value works).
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
- The PC detects timestamp wrap-around when a value is smaller than the previous one.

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
| `HW_FAIL` | the FDCAN hardware refused to start/configure the channel |

---

## 6. Status lines (board → PC) [own]

Format: `# <TYPE> [<ch>] <key>=<value> ...`
Values contain no spaces. Parse by splitting on spaces, then `key=value`.

### `# INFO`
```
# INFO name=CAN-USB-Interface fw=0.1.0 ch=2
```
Sent on `I` and when a program opens the COM port (DTR goes high).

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

- Messages from the board are not acknowledged by the PC (USB itself is reliable; loss can
  only happen in the board's ring buffer and is counted in `# STAT`).
- Only `S6`/`Y2` are guaranteed at first.
- Frames sent by the board are not reported back (no TX timestamp). The send OK reply only means "queued".

## 9. Reserved / future

- **Generator commands (Nucleo only), letter `G`:** "reserved" = `G` is not used for anything
  else, so it stays free for the generator. Same style: `<ch>G...`, meaning e.g. "on channel 1
  send 10 000 frames, 2 000 per second, 64 bytes, FD with BRS". Exact syntax defined when the
  Nucleo firmware is built.
- **Possible extension: hardware TX timestamps.** Report each frame the board sent, with the
  exact time it went out (FDCAN TX event FIFO). Gives a complete trace including the board's own
  frames. Not needed for the planned tests, so not implemented.
- **Sequence number:** every generated frame carries a 32-bit counter (0, 1, 2, …) in its first
  4 data bytes. The PC finds lost frames as gaps (e.g. 41 then 43 → 42 lost).

---

## 10. Implementation notes (firmware)

- `protocol.c` is **pure** (no HAL): `protocol_format_frame()`, `protocol_parse_line()` → `cmd_t`,
  status-line formatters. Can be unit-tested on the PC; moves to `firmware/common/` later.
- `usb_in.c`: collect bytes until `\r`/`\n`, hand complete lines to the main loop.
- `app.c`: `switch` on the parsed command → calls `can_if_*`, writes the reply.
- `can_if.c`: open/close/set speed/send/status per channel. All per-channel state is an array of 2.
- RX letter selection: FD? → (BRS? `b` : `d`) : (RTR? `r` : `t`); uppercase if extended ID.
- Use hand-written hex/decimal printers, not `printf` (speed).
