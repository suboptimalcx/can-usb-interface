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

<p align="center"><b>Status: work in progress.</b> The PCB firmware is complete and verified on hardware.
The PC tool, the traffic generator and the benchmarks are in progress.</p>

---

## About the project

The Controller Area Network (CAN) is the standard communication bus in vehicles and industrial machines.
To observe or test a CAN network from a PC, an interface is needed that receives every frame on the bus
and forwards it to the computer.

This repository contains the complete design of such an interface, which I developed as my engineering thesis:

- a **custom printed circuit board** based on the STM32G491 microcontroller with two CAN FD transceivers,
- **firmware** that receives frames on two independent buses and forwards them to a PC over USB,
- a **PC tool** in Python for reading, sending and testing frames *(in progress)*,
- a **traffic generator** on a NUCLEO-G491RE board and a set of **benchmarks** *(planned)*.

### About this board

This is my **first hardware project and my first PCB design**. I'm a computer science student, not an
electronics engineer, so the board was a learning project, starting with no prior experience in circuit
design. The design decisions, the problems I ran into and how I solved them are described in the thesis.

Please treat the hardware as an **amateur design**: it works reliably on the bench, but it has not been
certified or tested to industrial or automotive standards.

**Known limitations**
- **No isolation moat:** the CAN side is not separated from the USB side, so the PC's ground is
  connected to the CAN bus ground. Commercial adapters often isolate the two.
- **Spacious layout:** the board is larger than it needs to be. I chose generous spacing over a compact
  layout to lower the risk of mistakes that would require a second, costly manufacturing run.

## Key features

| Feature | Description |
|---|---|
| Two independent channels | Two separate CAN buses handled at the same time |
| CAN FD with bit-rate switching | 500 kbit/s arbitration phase, 2 Mbit/s data phase, up to 64 data bytes |
| Classic CAN | Classic CAN 2.0A/B and CAN FD frames can share the same bus |
| Hardware timestamps | Each frame is timestamped by the CAN controller at its start of frame, with 1 µs resolution |
| Driver-free USB | Enumerates as a USB CDC virtual COM port on Windows and Linux |
| Loss accounting | Frames are never dropped silently: every loss is counted and reported |
| Command protocol | Text protocol based on slcan (LAWICEL) with CAN FD extensions: open channels and send frames from any serial terminal or script |
| Bus health reporting | Per channel: error state (active / warning / passive / bus-off), error counters and last error type; automatic bus-off recovery |

## Hardware

| Component | Selection |
|---|---|
| Microcontroller | STM32G491CET6: Arm Cortex-M4, 160 MHz, two FDCAN controllers, native USB |
| CAN transceivers | 2× Texas Instruments TCAN3414 (CAN FD, rated up to 5 Mbit/s) |
| USB | USB-C, Full Speed (12 Mbit/s), bus-powered |
| Clocking | 12 MHz crystal → PLL: 160 MHz system clock, 80 MHz CAN kernel clock. USB from the internal 48 MHz oscillator, trimmed by the Clock Recovery System using USB start-of-frame packets |
| Other | Activity LED per channel, SWD debug connector |
| Design / manufacturing | Altium Designer; manufactured and assembled by JLCPCB |

## Firmware architecture

The firmware is bare-metal C (no RTOS), based on the STM32 HAL. All clock, pin and CAN bit-timing settings
live in the STM32CubeMX project file (`.ioc`).

```
 CAN bus ─► FDCAN controller ─► RX interrupt ─► ring buffer ─► main loop ─► USB CDC ─► PC
            (SOF timestamp,     (empties the    (one per       (formats frames,
             3-frame RX FIFO)    hardware FIFO)  channel)       sends in batches)
```

1. **Reception:** the FDCAN controller stores each frame in a 3-element hardware FIFO, together with a
   16-bit timestamp captured at the start of frame from timer TIM3.
2. **Interrupt:** the receive interrupt empties the hardware FIFO into a per-channel ring buffer and converts
   the 16-bit hardware timestamp into a 32-bit microsecond time base (TIM2).
3. **Main loop:** frames are formatted as text lines and collected in an output buffer. Whenever the USB
   endpoint is free, the buffer is handed over to the USB stack (double buffering).
4. **Back-pressure:** if the PC reads too slowly, frames wait in the ring buffers. A frame is dropped only
   when its ring buffer is full, and every drop is counted.

The timestamp accuracy was verified on the board: for a minimal classic frame the measured delay between
the start of frame and the interrupt is 103 µs, which matches the calculated frame length (~98 µs) plus
the interrupt response time.

## Communication protocol

The board talks to the PC with a text protocol based on **slcan (LAWICEL)** and its CAN FD extension
from the CANable 2.0 firmware, extended with a channel number, microsecond timestamps and status reports.
The full specification is in [`docs/protocol.md`](docs/protocol.md).

Every received frame is one line: `<channel><type><id><dlc><data><timestamp>`

```
1t1238DEADBEEF001122330012D687
│││  ││               └ timestamp: µs since start-up (8 hex digits, wraps after ~71 min)
│││  │└ data bytes (hex)
│││  └ length code (DLC, 0–F; F = 64 bytes)
││└ identifier (3 hex digits standard, 8 extended)
│└ type: t/T classic, r/R remote, d/D CAN FD, b/B CAN FD with bit-rate switch (uppercase = extended ID)
└ channel: 1 or 2
```

Example session (`→` = sent by the PC):

```
→ 1O                                  open CAN1 (500 kbit/s, 2 Mbit/s data phase)
                                      (empty line = OK)
1t1238DEADBEEF001122330012D687        a received frame
→ 1t1238DEADBEEF00112233              send a frame on CAN1
                                      OK (queued)
# BUS 1 state=PASSIVE tec=128 rec=0 lec=ACK     status change: nobody acknowledged the frame
# STAT 1 hw_lost=0 ring_drop=0 tx_full=0        loss counters
```

## Repository structure

```
can-usb-interface/
├── firmware/
│   └── CAN-USBReaderV3/   PCB firmware (STM32CubeMX + CMake)
├── tool/                  Python tool (in progress)
├── tests/                 automated tests and benchmarks (planned)
├── docs/                  protocol specification and images
├── LICENSE
└── README.md
```

The PCB design files (Altium Designer) are kept in a separate repository.

## Building and flashing

**Requirements:** [STM32CubeCLT](https://www.st.com/en/development-tools/stm32cubeclt.html)
(GCC toolchain, CMake, Ninja, STM32CubeProgrammer). VS Code with the STM32Cube extension is optional.

```powershell
cd firmware/CAN-USBReaderV3
cmake --preset Debug
cmake --build --preset Debug
STM32_Programmer_CLI -c port=SWD mode=UR -w build/Debug/CAN-USBreaderV3.elf -v -rst
```

> **One-time option-byte setup for a new board.** On the STM32G491, pin PB8 is shared between CAN1 RX
> and BOOT0. The idle CAN transceiver pulls it high, which would start the system bootloader instead of
> the application. Configure the option bytes once so that the pin is ignored at reset:
> ```
> STM32_Programmer_CLI -c port=SWD -ob nSWBOOT0=0 nBOOT0=1
> ```

After flashing, open the board's virtual COM port in any serial terminal (e.g. PuTTY with local echo on).
The baud-rate setting is ignored over USB. The board answers with a `# INFO` line. Type `1O` (Enter) to open CAN1;
received frames then appear as text lines. Channels start closed, so the board does not join a bus until asked.

## Project status

**Implemented and verified on hardware**
- [x] Clock tree and USB CDC communication
- [x] Reception on both channels: classic CAN and CAN FD with bit-rate switching
- [x] Interoperability with a commercial adapter (CANable 2.0 with Cangaroo)
- [x] Hardware start-of-frame timestamps with 1 µs resolution
- [x] Per-channel ring buffers with drop counting
- [x] Communication protocol with commands: channel configuration, frame transmission ([`docs/protocol.md`](docs/protocol.md))
- [x] Bus error reporting and automatic bus-off recovery (tested with a forced bus fault)

**In progress / planned**
- [ ] Python tool: receive, send, automatic device detection
- [ ] Traffic generator firmware for NUCLEO-G491RE
- [ ] Benchmarks: maximum loss-free frame rate, two channels under load, latency, overflow behaviour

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