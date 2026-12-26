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
| Hardware tests | `tests` | Automated tests with both boards *(in progress)* |

The PCB design files (Altium Designer) are kept in a separate repository.

## Features

- **Two channels** working at the same time, each with its own settings
- **Classic CAN and CAN FD:** 500 kbit/s, with an optional 2 Mbit/s data phase (BRS), up to 64 data bytes
- **Hardware timestamps** taken at the start of each frame, 1 µs resolution
- **Loss reporting:** lost frames are detected and reported, never dropped silently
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

The traffic generator sends frames with a sequence number and a known data pattern, so the PC can detect
every lost or damaged frame. See [`firmware/generator-nucleo/README.md`](firmware/generator-nucleo/README.md).

First bench results, one channel, generator at maximum speed:

| Traffic | Frames sent | Frames lost | Rate |
|---|---|---|---|
| Classic CAN, 8 bytes | 10,000 | 0 | 4,160 frames/s |
| CAN FD, 64 bytes, 500 kbit/s | 3,000 | 0 | 829 frames/s |
| CAN FD, 64 bytes, 2 Mbit/s data phase* | 100,000 | 0 | 2,898 frames/s |

\* The generator's transceiver is rated for 1 Mbit/s only. This was measured with a short bench cable.

The interface was also checked with a commercial adapter (CANable 2.0 with Cangaroo).

**In progress:** automated hardware tests covering both channels under full load, timestamp accuracy and
behaviour on overload.

The PC tool has its own tests, which need no hardware: `python -m pytest tool/tests`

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