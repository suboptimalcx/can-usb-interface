<h1 align="center">CAN-USB Interface</h1>

<p align="center">
  <b>A two-channel CAN / CAN FD to USB interface: hardware, firmware and PC software</b>
</p>

<p align="center">
  <img src="docs/images/CAN-USBReader_V3_spin.gif" alt="3D render of the CAN-USBReader V3 board" width="480">
</p>

<p align="center">
  Engineering thesis · Silesian University of Technology · 2026<br>
  <i>Design and Implementation of a Multi-Channel CAN/CAN FD to USB Interface</i><br>
  <i>(Projekt i realizacja wielokanałowego interfejsu CAN/CAN FD – USB)</i>
</p>

---

## Overview

This interface connects two independent CAN / CAN FD buses to a PC over USB. It receives every frame,
adds a hardware timestamp and forwards it as a line of text. It can also send frames.

The repository contains all the software of the system:

| Part | Location | Function |
|---|---|---|
| Interface firmware | `firmware/CAN-USBReaderV3` | Runs on the custom PCB: CAN ↔ USB |
| PC tool `canlink` | `tool` | Python library and command line: read, send, log, live monitor |
| Traffic generator | `firmware/generator-nucleo` | Runs on a NUCLEO-G491RE: sends numbered frames to test the interface |
| Protocol | `docs/protocol.md` | Text protocol used by both boards and the PC tool |
| Hardware tests | `tests/hil` | Automated tests with both boards: losses, timestamps, overload, latency |

The PCB design files (Altium Designer) are kept in a separate repository.

## Features

- **Two channels** working at the same time, each with its own settings
- **Classic CAN and CAN FD:** 500 kbit/s, with an optional 2 Mbit/s data phase (BRS), up to 64 data bytes
- **Hardware timestamps** taken at the start of each frame, 1 µs resolution
- **Loss reporting:** every frame the interface has to drop is counted and reported
- **Bus diagnostics:** error state, error counters, last error type, automatic bus-off recovery
- **No driver needed:** appears as a virtual COM port and works with any serial terminal

## Hardware

| Component | Selection |
|---|---|
| Microcontroller | STM32G491CET6: Arm Cortex-M4 at 160 MHz, two FDCAN controllers, native USB |
| CAN transceivers | 2× TI TCAN3414 (CAN FD, up to 5 Mbit/s), 120 Ω termination on board |
| USB | USB-C connector, Full Speed (12 Mbit/s), bus-powered |
| Other | One LED per channel, SWD debug connector |

**Limitations**
- The CAN side is not isolated: the PC and the CAN bus share the same ground.
- The termination is always on and cannot be switched off.
- This is my first PCB design. It works reliably on the bench, but it is not certified to industrial or
  automotive standards.

## How it works

```
 CAN bus ─► FDCAN controller ─► RX interrupt ─► ring buffer ─► main loop ─► USB CDC ─► PC
            (timestamp,                         (128 frames    (frame → text,
             3-frame FIFO)                       per channel)   sent in batches)
```

1. The FDCAN controller receives a frame and stores its timestamp.
2. An interrupt moves the frame from the small hardware FIFO into the ring buffer of its channel.
3. The main loop converts frames to text and sends them over USB in batches.
4. If the PC reads too slowly, frames wait in the ring buffer. When it is full, new frames are dropped and counted.

The firmware is written in C on top of the STM32 HAL, without an operating system.

## Protocol

The text protocol is based on **slcan (LAWICEL)** and the CAN FD extension of the CANable 2.0 firmware. It adds
channel numbers, timestamps and status reports. Every received frame is one line:

```
1t1238DEADBEEF001122330012D687
│││  ││               └ timestamp: µs since start-up (8 hex digits, wraps after ~71 min)
│││  │└ data bytes (hex)
│││  └ length code (DLC, 0–F; F = 64 bytes)
││└ identifier (3 hex digits standard, 8 extended)
│└ type: t/T classic, r/R remote, d/D CAN FD, b/B CAN FD with bit-rate switch (uppercase = extended ID)
└ channel: 1 or 2
```

Full specification: [`docs/protocol.md`](docs/protocol.md)

## Getting started

### 1. Flash the firmware

Requires [STM32CubeCLT](https://www.st.com/en/development-tools/stm32cubeclt.html)
(compiler, CMake, Ninja, programmer) and an ST-LINK.

```powershell
cd firmware/CAN-USBReaderV3
cmake --preset Release
cmake --build --preset Release
STM32_Programmer_CLI -c port=SWD mode=UR -w build/Release/CAN-USBreaderV3.elf -v -rst
```

> **One-time option-byte setup for a new board.** On the STM32G491, pin PB8 is shared between CAN1 RX
> and BOOT0. The idle CAN transceiver pulls it high, which would start the system bootloader instead of
> the application. Configure the option bytes once so that the pin is ignored at reset:
> ```
> STM32_Programmer_CLI -c port=SWD -ob nSWBOOT0=0 nBOOT0=1
> ```

### 2. Install the PC tool

Requires Python 3.10 or newer. Run from the repository root:

```powershell
pip install -e "tool[monitor]"
```

### 3. Use it

```powershell
canlink list                    # find the board
canlink read                    # print frames from both channels
canlink read --log out.csv      # also save them to a file
canlink send 1 123#DEADBEEF     # send a frame on CAN1
canlink monitor                 # live table, one row per ID
```

More commands and the Python library: [`tool/README.md`](tool/README.md)

## Testing

The traffic generator sends numbered frames with a known data pattern to both channels at once, so the PC can
detect every lost or damaged frame. All frame types and lengths, edge-case IDs and listen-only mode passed.

**Full bus load,** 100,000 frames per channel:

| Traffic | Rate per channel | Lost, one channel | Lost, both channels |
|---|---|---|---|
| Classic CAN, 8 bytes | 4,182 frames/s | 0 | 0 |
| Classic CAN, 8 bytes, extended ID | 3,557 frames/s | 0 | 0 |
| Classic CAN, 4 bytes | 6,006 frames/s | 0 | 0 |
| CAN FD, 64 bytes, 500 kbit/s | 830 frames/s | 0 | 0 |
| CAN FD, 8 bytes, 2 Mbit/s data phase* | 9,033 frames/s | 0 | 0 |
| CAN FD, 64 bytes, 2 Mbit/s data phase* | 2,898 frames/s | 0 | 2.1 % on CAN2† |

\* The generator's transceiver is rated for 1 Mbit/s only. This was measured with a short bench cable.<br>
† More data than USB can carry, so this case fails in pytest. The interface counted every lost frame.

**USB limit:** no losses up to 792 kB/s on the test PC, 95 % of the highest possible load (last row of the table).

<p align="center"><img src="docs/images/test_usb_limit.png" alt="Lost frames against the USB data rate" width="640"></p>

**Timestamps:** the same frame gets the same time on both channels, within 1 µs (60,000 frames).

<p align="center"><img src="docs/images/test_timestamps.png" alt="Time difference between the channels and time between two frames" width="640"></p>

**Overload:** at full classic CAN load, the PC can stop reading for about 83 ms before the buffers are full. The
interface alone covers 37 ms of this, the Windows buffer the rest. After about 1 in 20 pauses of 50 ms or more, one
USB packet (one frame per channel) was also missing without being counted, probably lost in the Windows driver.

<p align="center"><img src="docs/images/test_overload.png" alt="Lost frames against the time the PC did not read" width="640"></p>

**Latency:** from sending on CAN1 to receiving on CAN2, including USB in both directions, a frame takes 0.58 ms
(median) and 99 % arrive within 1.23 ms, without other traffic.

<p align="center"><img src="docs/images/test_latency.png" alt="Histogram of the latency" width="640"></p>

**Long run:** two runs of 80 minutes at full classic CAN load on both channels. No frame was damaged, and the time
stayed correct when the interface's 32-bit clock started again from 0.

| Run | Frames | Lost | Counted by the interface |
|---|---|---|---|
| 1 | 40,147,200 | 979 (0.0024 %) | 979 |
| 2, PC in normal use | 40,147,200 | 12 (0.00003 %) | 10 |

In run 2, which also logged the pauses, every loss happened while the PC did not read for a moment (54 to 83 ms).
The single gap in run 1 fits a pause of about 200 ms. The graph shows run 2.

<p align="center"><img src="docs/images/test_soak.png" alt="Received frames per second and clock difference over 80 minutes" width="640"></p>

**Run the tests:** connect both boards to the PC and wire the [generator](firmware/generator-nucleo/README.md), CAN1
and CAN2 together as one bus.

```powershell
pip install -e "tool[test]" matplotlib
python -m pytest tests/hil           # frame types and full load, about 12 minutes
python tests/hil/sweep_load.py       # USB limit, about 10 minutes
python tests/hil/timestamps.py       # these three take about 3 minutes together
python tests/hil/overload.py
python tests/hil/latency.py
python tests/hil/soak.py             # long run, 80 minutes
python -m pytest tool/tests          # PC tool only, no hardware needed
```

The interface was also checked with a commercial adapter (CANable 2.0 with Cangaroo).

## Disclaimer

This is an educational project. The hardware and software are provided as-is, without any warranty.
Do not connect the device to safety-relevant systems, such as the CAN bus of a vehicle in use, without
understanding the risks: an active CAN node can disturb a bus.

## License

Released under the [MIT License](LICENSE).

The MIT license covers my own code only. Third-party files keep their original licenses:

| Component | License |
|---|---|
| STM32G4 HAL driver (`Drivers/STM32G4xx_HAL_Driver`) | BSD-3-Clause |
| CMSIS (`Drivers/CMSIS`) | Apache-2.0 |
| STM32 USB Device Library (`Middlewares/ST`) | ST Ultimate Liberty license SLA0044 (see file headers) |
| CubeMX-generated files (startup code, linker script, init code) | STMicroelectronics terms stated in each file header |