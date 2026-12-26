# canlink

Python library + command-line tool for the 2-channel CAN/CAN FD → USB board.
Talks the text protocol in [docs/protocol.md](../docs/protocol.md). Only dependency: pyserial.

## Install

```
pip install -e tool              # or "tool[monitor]" to also get rich for canlink monitor
```

## Command line

```
canlink list                                   find boards
canlink status                                 version, bus state, counters
canlink send 2 123#DEADBEEF                    send a classic frame on CAN2
canlink send 2 12345678##1AABB -n 10 -i 100    FD+BRS, extended ID, 10× every 100 ms
canlink read                                   print frames from both channels (Ctrl+C stops)
canlink read -c 1 --log out.csv --summary      CAN1 only, log to CSV, one line per second
canlink monitor                                live table, one row per ID (rate, cycle time, changed bytes)
```

Monitor keys: ↑ ↓ PgUp PgDn Home End scroll, `c` compact (one line per ID), `q` quit.

Frame syntax as in `cansend`: `ID#data`, `ID##<flags><data>` = FD (flag 1 = BRS), 8-digit ID = extended, `ID#R` = remote.
Options for every command: `--port COM5`, `-b 500k`, `-d 2M`.

## Library

```python
from canlink import CanDevice, Frame

with CanDevice.find() as dev:
    dev.open_channel(1)
    dev.send(Frame(ch=1, id=0x123, data=b"\x01\x02"))
    print(dev.recv(timeout=1.0))
```

### Traffic generator (Nucleo)

The board reads what the Nucleo ([firmware/generator-nucleo](../firmware/generator-nucleo)) sends:

```python
from canlink import CanDevice, Frame

with CanDevice.find() as dev, CanDevice.find_generator() as gen:
    dev.open_channel(1)                  # must be open: it ACKs the frames
    gen.open_channel(1)
    result = gen.generate(1, "t", 0x123, dlc=8, count=10_000, rate=1000)   # waits until all are sent
    frames = [e for e in dev.collect(0.2) if isinstance(e, Frame)]
    print(result.state, result.sent, len(frames))
```

- Frame types: `t` classic, `d` FD, `b` FD+BRS, uppercase = extended ID. `rate=0` = as fast as possible.
- Endless: `generate(..., count=0, wait=False)`, then `gen_stop(1)` returns the result.
- If nobody ACKs, `generate()` stops the generator after a timeout and raises `DeviceTimeout`.

## Files

| File | What |
|---|---|
| `canlink/protocol.py` | text line ↔ objects (`Frame`, `BusStatus`, ...), no serial port |
| `canlink/device.py` | `CanDevice`: finds the board, sends commands, a background thread reads frames |
| `canlink/cli.py` | the `canlink` command |
| `canlink/monitor.py` | `canlink monitor` (table logic + drawing with rich) |
| `tests/` | `python -m pytest tool/tests` (no hardware needed) |
| `benchmarks/bench_parser.py` | PC-side processing speed vs. the board's maximum (fake port, no USB/driver time) |
