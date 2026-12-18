# Protocol Emulator: write-up

*Rajat Gupta, Year 2 Electrical Engineering, National University of Singapore. Tiny Tapeout, IHP 130 nm (SG13CMOS5L), 8x4 tiles.*

> Sections marked **[after the bench]** are still being filled in from the hardware footage.

## 1. Introduction

I am on the NUS Mars Rovers team, where I design the power distribution boards and work on the sensors and the motor CAN bus. While testing the drive train, I kept running into the same problem: one test needs a CAN bus to command the CubeMars motors, an I2C bus to read the power monitor and an SPI bus to sample the current sense, and every bus comes from a different chip or a different microcontroller peripheral, each with its own timing and quirks. If the buses are not on one clock, it is also hard to line up what the motor was told with what the power board saw.

Jane Street's challenge asks for an open-source protocol emulator ASIC: a small chip with an instruction set built for reading pins, writing pins and counting cycles precisely enough that a real protocol can be written as software. This matched my problem exactly, so the question I set myself was:

**Can one small chip be programmed to speak protocols it was not designed for, including running several of my rover bench's buses at once, while being verified well enough to tape out?**

What I built: a chip with three small engines that share a program memory. The engines know nothing about any protocol. They provide generic pieces (shift registers, FIFOs, a bit timer that locks onto bus edges, a bit stuffer, a CRC unit, a clocked serial shifter), and the protocol is a short program of 4 to 49 sixteen-bit words. One engine is a full CAN 2.0A/B data-frame node, another an I2C master, another an SPI master, and three of them fit in the 64-word program memory together. In total there are 30 programs, and eight of them were written in December, weeks after the hardware was frozen, with no change to the RTL (§4).

**What makes it more than a PIO clone.** PIO is built for pins; this chip is built for buses. A hardware bit-stuffer, a CRC unit and a bus-monitor mode put a *complete CAN data-frame node in a 45-word program, with no CPU in the bit loop* — where the best-known PIO CAN stack, can2040, pushes the stuffing, CRC and framing onto a Cortex-M0+ in interrupt handlers (§2). That one difference turns the same silicon into a CAN **test instrument**: it discovers an unknown bus, emulates a device with injectable faults, and runs a targeted **bus-off attack** that forces a chosen node off the bus — none of which a normal CAN controller can do (§4). And the chip is taped out from a **Hardcaml** description proven equal to the hand-written Verilog, clock for clock (§5). Those three — bus framing inside the engine, the CAN security instrument, and the proven Hardcaml tape-out — are what I would point a judge to first.

| At a glance | |
|---|---|
| Engines | 3, sharing a 64 x 16-bit program memory and a 32-bit cycle counter |
| Programs | 30, from WS2812 LEDs to CAN with arbitration and ARM Serial Wire Debug |
| Clock | rated 40 MHz, signed off at the slow corner (1.08 V, 125 C); the layout has slack up to 57 MHz there and 90 MHz at the typical corner |
| Area | 51% of the 8x4-tile core (routing-limited: the busiest metal layer is 91-96% full), 3,286 flip-flops |
| Written in | Verilog, then again in Hardcaml; the taped-out Verilog is generated from Hardcaml and formally proven equal to the hand-written version |
| Verified by | a golden model compared on every clock, 41 cocotb tests across 11 modules, formal proofs with planted bugs, 99% toggle coverage, gate-level simulation |

## 2. Background

### What a wire protocol needs

Almost every wire protocol is built from the same few things: bits that leave and arrive at the right moments, shift registers that turn words into bits and back, and some framing around them (start and stop bits, bit stuffing, CRCs, acknowledgements). UART, for example, is a start bit, eight data bits and a stop bit at a fixed rate. CAN adds arbitration (two nodes can start sending at once, and the one sending a 0 wins), bit stuffing (after five equal bits the sender adds an opposite bit so the receivers can stay in sync) and a 15-bit CRC. So a chip that provides these pieces in a general form can run any of them: each protocol is just a small program that arranges the pieces.

### What already exists, and what this adds

This idea is not new, and I based my design on what already works:

- **RP2040 / RP2350 PIO** (Raspberry Pi): small state machines with a nine-instruction ISA, used for VGA, WS2812 and extra UARTs. My instruction set is close to PIO on purpose, so the programming model is familiar.
- **TI PRU, NXP FlexIO, XMOS**: other small cores or blocks for timed pin control.

These are all built into larger proprietary chips, and, crucially, **PIO is built for pins, not for framed buses.** When people use PIO for a real bus protocol, the framing falls back on the CPU. The clearest example is [can2040](https://github.com/KevinOConnor/can2040), the well-known software CAN stack for the RP2040: it puts the bit-level signalling on one PIO block, but the bit-stuffing, the CRC and the framing run on a Cortex-M0+ in interrupt handlers with DMA, and it does not implement error frames. [Pico-PIO-USB](https://github.com/sekigon-gonnoc/Pico-PIO-USB) does low-speed USB with a whole PIO block (3 state machines, all 32 instructions) plus a 1 ms CPU timer and interrupt service routines.

What my chip adds is exactly the pieces PIO lacks for buses, so that the framing lives *in the engine* instead of on a CPU: a bit timer that follows the other device's clock, a hardware bit stuffer, a CRC unit, bus monitoring for arbitration, and a shared timestamp counter. The effect is concrete and measurable in program size:

| Job | A PIO-based approach today | This chip |
|---|---|---|
| CAN 2.0 | can2040: bit-level on one PIO block, but stuffing, CRC-15 and framing on the Cortex-M0+ in interrupts, plus DMA; no error frames | `can.pio`: one 45-word engine is the whole data-frame node — arbitration, hardware stuffing, CRC-15, ACK, timestamp — with **no CPU in the bit loop**; the host only loads the program and reads back frames |
| Low-speed USB | Pico-PIO-USB: a full PIO block (3 state machines, 32 instructions) + a 1 ms CPU timer + ISRs | `usb_dev_*`: 63 of 64 words across the 3 engines do the live bit timing and packet classify/respond. NRZI, stuffing and CRC are precomputed on the host — an honest split, the same shape as can2040's, but on engines never designed for USB |

The CAN row is the heart of the argument: a 45-word program that is a complete data-frame node with the CPU out of the bit loop is something the PIO programming model cannot do without the host, and it is what the on-chip stuffer, CRC and MONITOR mode buy. The pieces are explained next.

### The constraints

Tiny Tapeout gives each design a fixed area of tiles and a small number of pins. The 8x4 tile size is one of the largest available, but it still has to hold the engines, their FIFOs and the program memory, which is made of ordinary flip-flops (1,024 bits of it). There are 24 digital pins: 4 for the host SPI port, 1 for an interrupt, and 19 for protocols. The chip is built with the open-source flow (Yosys for synthesis, OpenROAD through LibreLane for place and route) in GitHub Actions, which stops any job after 6 hours. This limit ended up shaping a lot of my decisions (§5).

## 3. Architecture

![Architecture](img/architecture.svg)

```
            host MCU (RP2350 / ESP32)
                 |  SPI: registers, program memory, FIFOs
        +--------+---------------------------------------------+
        |   program memory 64 x 16 (shared)       TIME (32-bit)|
        |      |            |            |                     |
        |  engine 0     engine 1     engine 2      4 events    |
        |  X Y OSR ISR  ...          ...                       |
        |  TX/RX FIFO   bit timer    serial unit               |
        |  CRC, stuffer, monitor                               |
        +------+----------------+-------------------+----------+
               | 14 outputs      | 13 inputs         | open-drain
               +-----------------+-------------------+
                  uio[7:0] (bidirectional), uo_out[7:2], ui_in[7:3]
```

A host microcontroller loads programs and moves data through an SPI port. Each engine runs one instruction per tick, from its own wrap range in the shared program memory. There are eight instructions (JMP, WAIT, IN, OUT, PUSH/PULL, MOV, SET, CTL); the full encoding is in [ISA.md](ISA.md).

The engines are deliberately protocol-agnostic. Every extra piece of hardware was added only because several protocols needed it:

| Piece | What it does | Used by |
|---|---|---|
| Bit timer with edge resync | Counts bit periods. Any bus edge restarts the count, so the timer follows the transmitter's clock instead of drifting | UART RX, CAN, Manchester, DMX |
| Two pacing points | A paced pin write waits for the next bit start; any other paced instruction waits for the sample point. This means one engine can drive a bit and read it back in the same bit time | CAN TX with arbitration, UART TX/RX, 1-Wire slots |
| Serial unit | `IN/OUT PINS, n` moves n bits through one pin, one per tick, with an optional generated clock (CPOL/CPHA), duplex sampling and clock stretching | SPI (all modes), I2C, CAN fields, UART bytes |
| Bit stuffer | Both-levels (CAN) or ones-mode stuffing on transmit, destuffing on receive, including a stuff bit straight after a field | CAN, HDLC-style. (USB's NRZI stuffing is done on the host, because it has to happen after NRZI encoding) |
| CRC unit | Any width from 1 to 32 bits, any polynomial, fed from the bits sent or received | CAN (CRC-15), 1-Wire (CRC-8), CRC-32 |
| Monitor mode | "Does the bus equal the last bit I sent?" as a jump condition, and no resync on my own dominant bits | CAN arbitration, bit-error detection, the bus-off attack |
| Shared TIME | Every engine can read the same 32-bit cycle counter | timestamped CAN frames; lining up buses on one clock |
| `OUT PC` | A computed jump: a word from the host names the routine to run | I2C steps (start, byte, stop), 1-Wire steps |
| `CTL BAUD` | An engine writes its own bit timer | auto-baud UART, changing rate mid-frame |

## 4. What one engine can be

| Program | Words | What it does |
|---|---|---|
| `can.pio` | 45 | CAN 2.0A/B data-frame node: receives and ACKs every good frame, transmits with arbitration and an ACK check, timestamps every start of frame |
| `can_fault.pio` | 49 | the CAN node plus fault injection (a frame sent with its CRC inverted), for device emulation |
| `can_busoff.pio` | 22 | targeted bus-off attack: drive dominant over one chosen identifier's frames until that transmitter goes bus-off, other identifiers untouched (§4, uniqueness) |
| `brs_tx.pio` | 19 | two bit rates in one frame, switched at the sample point (the CAN FD bit-rate switch) |
| `i2c_master.pio` | 13 | START / repeated START / STOP, ACK/NACK, clock stretching |
| `spi_master.pio` / `spi_auto.pio` | 6 / 4 | SPI master, any mode, full duplex; the compact version uses autopull/autopush |
| `spi_byte.pio` | 10 | SPI mode 0 with per-byte chip-select from the host (used for the SD card) |
| `uart_tx.pio` / `uart_rx.pio` | 6 / 10 | 8N1, receiver locked to every edge, framing errors flagged |
| `uart_autobaud.pio` | 37 | UART receiver that finds the sender's baud rate by itself |
| `ws2812.pio` / `ws2812_fill.pio` | 6 / 13 | WS2812 / NeoPixel strips; the fill version paints a whole strip from one colour word |
| `onewire.pio` | 21 | 1-Wire master (DS18B20 temperature sensor) |
| `manchester_tx.pio` / `manchester_rx.pio` | 12 / 12 | Manchester coding; the receiver recovers the clock from the data |
| `ir_tx.pio` / `ir_nec_rx.pio` | 8 / 14 | IR remote on a 38 kHz carrier; NEC receiver using the bit timer |
| `dmx_tx.pio` | 15 | DMX512 stage lighting: break, mark-after-break, 8N2 at 250 kbit/s |
| `rgb_pwm.pio` | 18 | three PWM channels (an RGB strip) from one engine |
| `crc32.pio` | 8 | CRC-32 (Ethernet, zip, PNG), bit-exact with zlib |
| `swd.pio` | 28 | ARM Serial Wire Debug host: reads a Cortex-M's debug port |
| `ps2.pio` | 12 | PS/2 host: reads keyboard/mouse scan codes, sampling on the device's own clock |
| `jtag_idcode.pio` | 30 | JTAG master: walks the TAP to Shift-DR and reads a target's 32-bit IDCODE |
| `usb_dev_rx.pio` / `usb_dev_tx.pio` | 41 / 22 | low-speed USB HID device (63 of 64 words across the 3 engines) |
| `i2s_mic.pio` | 13 | I2S controller reading an ICS-43434 microphone |
| `servo.pio` | 8 | servo / ESC pulses |
| `edge_capture.pio` / `pin_logger.pio` | 6 / 8 | edge timestamps and pin-change logs, for the protocol detective |

### Flexibility: protocols added after the hardware was frozen

The judging puts flexibility first, so the honest test is the git history. The design RTL was frozen at commit `24a7166` on 22 November; nothing in `src/` or the Hardcaml hardware description has changed since (only tests and software have). **Eight programs were written after that freeze, with no change to the hardware**, which is the strongest evidence I have that the engines are genuinely protocol-agnostic:

| Program | Added | Commit | Needed from the hardware |
|---|---|---|---|
| `ws2812_fill.pio` | 9 Dec | `45a8faa` | the existing serial unit and delay field |
| `spi_byte.pio` | 10 Dec | `ff75eff` | per-byte CS control from the host |
| `usb_dev_rx.pio` / `usb_dev_tx.pio` | 10 Dec | `31b8e29` | the serial unit and pacing; NRZI/CRC on the host |
| `i2s_mic.pio` | 10 Dec | `7e2514d` | the generated serial clock |
| `can_busoff.pio` | 12 Dec | `8f7abaf` | MONITOR mode and edge resync |
| `ps2.pio` | 15 Dec | `58d0237` | WAIT on the device's own clock, the serial IN unit |
| `jtag_idcode.pio` | 18 Dec | `f1c7de4` | the SET and IN units (bit-banged TCK/TMS, samples TDO) |

(I do not claim "most programs came after the freeze": the git log shows the first ~20 programs were written 19-21 November, alongside the RTL. The eight above are the ones provably written against frozen hardware.)

The programs span deliberately different shapes, which is the point: WS2812 is pulse-width coding; 1-Wire shares one open-drain wire in time slots; Manchester carries the clock inside the data; IR is a 38 kHz carrier gated by marks and spaces; SWD turns one data wire around twice per transaction; DMX512 is UART plus a timed break; the I2S program makes the chip the clock master for a microphone. All pass against models in `test/`.

Only one protocol idea ever needed new hardware: a receiver that does not know the baud rate in advance. I added one instruction, `CTL BAUD`, which lets an engine write its own bit timer (period and sample point from X). With it, `uart_autobaud.pio` times the sender's 'U' character with a 2-clock counting loop, divides by shifting, writes the bit timer and then receives normally, at 10, 37 and 113 clocks per bit with nothing configured except the pins. The same instruction lets a program change rate mid-frame, which is what CAN FD does (`brs_tx.pio`). It cost 0.13% of the area; its timing cost is in §5.

The chip can also *recognise* protocols. `edge_capture.pio` timestamps a pin's edges, and the host's classifier names UART (and its baud rate), CAN, NEC IR, DMX512, WS2812, Manchester, SPI/I2C clocks or PWM from the timing alone. This is used in the rover demo to discover an unknown bus (§7).

### Uniqueness: a CAN test instrument in one chip

Because the CAN node lives entirely in the engine, the chip can do things a normal CAN controller cannot — a controller only ever sends and receives whole, well-formed frames. Running `can.pio`, `can_fault.pio` and `can_busoff.pio` in turn, the chip becomes a small CAN test instrument: it can **discover** an unknown bus's bitrate and talkers (the detective), **emulate** a device including a motor with injectable faults (`sw/motor_emu.py`), **inject** malformed frames (a deliberately wrong CRC), and run a **targeted bus-off attack** — watch for one chosen identifier, and drive a dominant bit over that transmitter's recessive bits so its transmit-error counter climbs by 8 each time, forcing it error-passive and then bus-off, while every other identifier is left untouched (the technique from Cho & Shin, CCS 2016). This is a bit-level manipulation that depends on MONITOR mode and edge resync; it is verified on the taped-out RTL in `test/test_canbusoff.py` (the chip decodes the armed identifier and drives dominant on it alone, leaving other identifiers untouched) and on the golden model in `sw/can_attack_check.py` (the same selective injection, plus the 32-hit climb to bus-off from CAN's error-counter rules); it is to be run on a real bus with PCAN-View in §7. **It is a security-research capability, demonstrated only on my own bench bus.**

## 5. Building it

### Fitting 8x4

My first complete design (4 engines, with configuration and program memory readable by the host) placed at 74.5% utilisation, which was too dense to route. I measured what each block cost and cut in this order:

| Change | Effect |
|---|---|
| Configuration and program memory made write-only (the host keeps its own copy) | their read multiplexers were about 15% of the chip |
| 3 engines instead of 4 | CAN now fits in one engine, so the bench still needs only three |
| 16-bit instructions (3-bit delay field) | 11% less program memory and read logic |
| IN and MOV share one source multiplexer | about 5,000 um^2 per engine |
| The serial unit added back (+5%) | it made every program 2-4x shorter, which is what lets the bench fit in 64 words |

The result is 51% utilisation of the 1.21 mm^2 core. That reads as half-empty, but the chip is **routing-limited, not cell-limited**: its busiest metal layer (Metal3) runs at 91-96% capacity, so the free area is what lets the wiring route at all.

### Timing closure

I signed off at the slow corner (1.08 V, 125 C), because that is where the chip is slowest and a rating below it would not be honest. My early runs at 50-60 MHz failed there, so I dropped the clock to 33 MHz and then bought speed back one measured step at a time:

| Run (all corners pass setup and hold unless noted) | Slow-corner slack | Worst-corner fmax | Slew / cap violations | Flow time |
|---|---|---|---|---|
| 30 ns, resource sharing on | 2.93 ns | 37 MHz | 508 / 150 | 5h20m |
| 30 ns, sharing off | 5.62 ns | 41 MHz | 201 / 72 | 5h04m |
| 30 ns, sharing off + two RTL path fixes | 5.92 ns | 41.5 MHz | 266 / 74 | 4h10m |
| 22 ns, spread placement, long-wire buffering | 1.26 ns | 48 MHz | 43 / 3 | 4h24m |
| 22 ns, the same plus `CTL BAUD` | -2.01 ns (failed) | 41.6 MHz | 15 / 0 | 4h30m |
| 22 ns, the Hardcaml-generated chip | did not route in 6 h | | | |
| **25 ns, the Hardcaml-generated chip with `CTL BAUD` (submitted)** | **7.47 ns** | **57 MHz** | **35 / 0** | **2h17m** |
| Typical corner, submitted design | 13.87 ns | 90 MHz | | |

![Timing closure](img/timing_story.svg)

What I learned at each step:

- **Resource sharing.** Yosys merged the three engines' shifters into shared multiplexer "supercells" and put one after the execute signal. The critical path was 86 logic levels; without sharing it is 59, for about 12% more cells. I turned sharing off.
- **RTL path fixes, tried and backed out.** I rewrote two paths so that the stuff-bit decision and the bit counts no longer waited on the full shifter and the opcode decode, and proved each rewrite changed no register or output (`formal/equiv.sh`). Before layout the worst path went from 19.3 to 15.8 ns, but after routing it gained only 0.3 ns, because the real path was dominated by wires, not logic. Worse, at 22 ns the layout with them overloaded Metal3 (117% of capacity) and detailed routing could not finish within 6 hours. I backed them out; they stay in the history, proven.
- **Wires were the real problem.** The timing report showed a small AOI gate driving 373 fF through a routing detour (7.2 ns slew, 5.2 ns on one gate, a quarter of the path). Spreading the placement to just above the utilisation and letting the resizer buffer any wire over 400 um removed most slew and capacitance violations and an hour of routing.
- **A tight target, then a looser one.** At 22 ns the resizer upsizes the critical gates, which helped, but it also packs the critical cells together. This chip is right at the limit of Metal3 (about 96% used), so adding `CTL BAUD` (0.13% of the area) tipped the layout into detours and cost 2 ns. At 25 ns the placement relaxed, Metal3 dropped to 91%, detailed routing finished in about an hour, and the shorter wires made the real worst path 17.5 ns: faster than any 22 ns run. Therefore I rated the chip at 40 MHz (the speed it was signed off at), with measured slack up to 57 MHz.

Because a GDS run took 4 to 6 hours, I also wrote `tools/sta_lite.sh`, a pre-layout timing estimate. It synthesises with LibreLane's own ABC script, reads the IHP Liberty tables and names the critical path in about three minutes, so I could rank RTL ideas before spending a GDS run on them.

Signing off at the slow corner costs nothing in function: every protocol's timing is a configuration value, and CAN at 1 Mbit/s still gets 40 clocks per bit at 40 MHz.

### Hardcaml

![Two descriptions of one chip, proven equal](img/hardcaml_flow.svg)

After the chip was working and verified in Verilog, I rewrote it in [Hardcaml](https://github.com/janestreet/hardcaml), the OCaml library Jane Street uses to generate its own FPGA and ASIC designs (`hardcaml/`). I did it one module at a time, and proved each Hardcaml module equal to its Verilog original before starting the next (§6 has the proofs).

Writing it in Hardcaml changed a few things:

- The three engines are a loop over one `Engine.create` function instead of a Verilog `generate` block, and the program memory is a list of 64 registers.
- Bit widths are checked when the circuit is built, so a width mistake is an error instead of a lint warning.
- The tests and the equivalence proofs run against the generated Verilog, so the same verification covers both versions.

The chip is **taped out from the Hardcaml-generated Verilog** (`src/hardcaml_chip.v`), with the hand-written Verilog in `src/` kept as the reference it is proven against.

Getting there was a physical problem, not a logical one. Hardcaml's `mux` on a long list becomes a decoded AND-OR, which for the program-memory read means 64 one-hot select lines across the whole memory, three times. That netlist overloaded Metal3 (99.6%) and could not route in 6 hours. I rewrote the large multiplexers as trees of 2:1 muxes, which matched the hand-written netlist's cell mix closely, yet at 22 ns it routed even worse (110.6%). At 25 ns it routed in about an hour. This taught me that two netlists proven logically identical can route very differently, and that on a chip this full, the placement target matters as much as the logic.

## 6. Verification

Because I cannot fix silicon after tapeout, I checked the chip in layers, where each layer catches a different kind of mistake. The full details and the list of bugs each layer found are in [VERIFICATION.md](VERIFICATION.md); everything runs in CI on every push.

| Layer | What it checks |
|---|---|
| Golden model | `docs/ISA.md` was written first, and `sw/pemu/model.py` implements it in Python, cycle by cycle |
| Differential fuzzing | the RTL is compared with the model on **every clock**, under random programs, configurations, pin activity and host traffic: 18 internal registers per engine, every output and every bus read (2 tests) |
| Protocols vs device models | 39 cocotb tests across 10 modules, each program against cycle-level models of the real parts: INA228, MCP3208, DS18B20, WS2812, an ARM SW-DP, CubeMars motors, a bit-level CAN bus with arbitration, a low-speed USB host, an ICS-43434 microphone, a PS/2 keyboard, a JTAG TAP, and zlib for CRC-32 |
| Formal proofs | the FIFO behaves exactly like an ideal queue for every input sequence (k-induction); for every program, a pin only changes when an engine whose own windows include it writes it, so engines cannot disturb each other |
| Equivalence | each Hardcaml module, and the whole chip, proven equal to the hand-written Verilog: every register and output bit on every clock (whole chip: 3,295 `$equiv` cells) |
| Coverage | 99.0% of all bits toggle both ways over the test suite; the engine logic 2,034 of 2,035 bits |
| Gate level | the chip-level tests on the synthesised netlist |
| Taped-out file | the pin-level suite is also run against `src/hardcaml_chip.v`, the exact file that is taped out |

To check that the proofs actually catch bugs, I planted deliberate bugs and confirmed that each one fails: five broken versions of the RTL for the property proofs, and three one-line bugs in the Hardcaml engine for the equivalence proof.

**What these layers cannot catch.** The golden model, the RTL and the device models were all written by me from one reading of each spec, so a mistake I made in both the model and the RTL would pass the differential test. The formal proofs cover structural properties (FIFO behaviour, pin isolation), not full ISA semantics, and the Hardcaml equivalence proves the two descriptions match, not that either is correct. The real independent checks are therefore the runs against third-party devices and instruments on hardware (§7): a real SD card, a real INA228, a real motor, a Windows laptop and phone enumerating the USB device, and PCAN-View reading the CAN bus.

The layers found real bugs. The fuzzer found that Icarus only re-evaluates a continuous assignment calling a function when the function's *arguments* change, so `MOV X, TIME` read a stale value in simulation but not in synthesis. The CAN tests found that a stuff bit is due straight after the last CRC bit when the CRC ends in five equal bits, which the receiver had read as the CRC delimiter. Coverage found three test gaps (the dividers' upper bits, CRC at 32 bits, host addresses above 0x3F).

## 7. Demos on hardware

The chip is at the fab until the March 2027 shuttle, so every demo runs on a Gowin GW2AR FPGA playing the exact taped-out RTL at 27 MHz, with an ESP32-C3 bridging the chip's SPI host port to a laptop. Each demo below has its raw logs in [`bench/`](../bench/); video links are in [DEMOS.md](DEMOS.md). **[trailer + per-demo clip links]**

**Room lights + power, three engines at once** (`bench/lights_2026-12-09/`, `sw/lights_power.py`). The FPGA runs three engines together: a NEC IR receiver (engine 0) decoding a projector's remote, a WS2812 strip fill (engine 1) lighting 115 LEDs, and an I2C master (engine 2) reading an INA228 power monitor (2 mOhm shunt) in the strip's 5 V line. Every remote button picks a colour, and the chip reports the strip's current draw. Three protocols the chip was not designed for, two of them against other makers' devices, on one clock.

**Rover steering bus** (`bench/rover_2026-12-09/`). The LED board drives a real CubeMars AK45-36 steering motor in servo mode over CAN at 250 kbit/s (extended frames, driver ID 116, SN65HVD230 transceiver), with a UTC-T01 USB-CAN dongle running PCAN-View as an **independent third-party instrument** on the bus. Three things ran here:
- **Discovery:** with no configuration, `edge_capture.pio` plus the classifier found the bus speed (250 kbit/s) on its own and identified the talker as a CubeMars motor in servo mode, driver ID 116 — listen-only.
- **Emulation with faults** (`sw/motor_emu.py`): the chip *becomes* the motor, ACKing the controller's commands and answering with position/velocity/torque from a wheel model on the laptop, so the rover firmware can be tested with no motor. Faults can be switched on live: a corrupted CRC (sent by the chip at the bit level), late or dropped replies, a frozen encoder, over-temperature, or the motor dropping off the bus. **[what the controller did under each fault]**
- **The bus-off attack** (§4) is planned on this bench in the January lab window, with PCAN-View as the victim showing its error counters climb to bus-off. **[after the bench]**

**SPI to a real SD card** (`bench/sdcard_2026-12-10/`). One engine runs `spi_byte.pio` (SPI mode 0, per-byte chip-select) and the host walks the SD card's SPI start-up — CMD0, CMD8, ACMD41, CMD58 — then reads the card's CID and CSD identity registers. Read-only: no block is read or written.

**The chip as a USB keyboard** (`bench/usb_2026-12-10/`). Low-speed USB (1.5 Mbit/s) was a stated stretch goal, and the chip has no USB hardware. `usb_dev_rx.pio` and `usb_dev_tx.pio` make the three engines a USB HID keyboard that enumerated on a Windows laptop and on a Samsung phone and typed a string; the laptop side precomputes each packet's NRZI/stuffing/CRC and loads it in time (measured turnaround 2.0-3.0 bit times).

### Several buses at once

The research question asked whether one chip could run several of the rover's buses at the same time. In simulation the three bench programs — CAN (45) + IR (14) + SPI (4) = 63 of 64 words — run together, verified in `test/test_bench.py` (`remote_rover_bench`): one remote button, decoded on one engine, becomes a CAN command from a second while a third samples SPI. On hardware, the room-lights demo above ran three engines at once (IR + WS2812 + I2C). The full physical three-bus rover bench — adding an MCP3208 current sampler on SPI alongside the live CAN and I2C — was not wired; that is left for when the silicon returns.

## 8. Evaluation

The question was whether one small chip can be programmed for protocols it was not designed for, run several of my rover bench's buses at once, and be verified well enough to tape out. I think it was answered: 30 programs run on unchanged hardware (apart from the one instruction added for auto-baud), eight of them written weeks after the RTL froze; three programs run together in the 64-word memory and three engines ran at once on hardware; and the design passes every Tiny Tapeout check with 7.5 ns of slack at the slow corner. The part not answered yet is the silicon itself, which comes back after the March 2027 shuttle.

| Strength | Effect |
|---|---|
| Protocol-agnostic engines | eight protocols were added as software weeks after the hardware froze (git-provable), which is the flexibility the challenge asks for |
| Framing in the engine, not the CPU | a 45-word program is a whole CAN data-frame node with no CPU in the bit loop, unlike PIO-based CAN |
| Golden model compared on every clock | any difference between the RTL and the specification shows up at the exact clock it happens |
| Third-party device and instrument interop | real SD card, INA228, CubeMars motor, PCAN-View, and a Windows/Android USB host — the independent checks the self-written layers cannot be |
| Formal proofs with planted bugs | the proofs cover every input sequence, and the planted bugs show they are not passing trivially |
| Two descriptions proven equal | the taped-out Hardcaml version and the hand-written Verilog reference check each other |
| Signed off at the slow corner | the 40 MHz rating holds at 125 C and low voltage, not only at room temperature |

| Limitation | Improvement | Nature |
|---|---|---|
| 64 words of program memory; the bench uses 63 | an SRAM macro instead of flip-flops would give more words for the same area | design constraint |
| 4-word FIFOs, so the host must keep up with fast buses | deeper FIFOs, or DMA on the host side | design constraint |
| USB NRZI/stuffing/CRC are done on the host, not the chip | the stuffer runs before NRZI; a post-NRZI mode would move it on-chip | design constraint |
| CAN is data frames only: no error frames or fault confinement | add an error-flag path on a CRC/form error (there is room, 45/64 words) | scope |
| The busiest routing layer is 91-96% full | leave more area margin, or reduce the three 64-to-1 program-memory read ports | physical |
| Host SPI runs at clock/8 (~5 Mbit/s at 40 MHz), so 10BASE-T is out of reach | a faster host path; Ethernet needs a 576-bit minimum frame against 160 bits of FIFO+OSR | design constraint |
| Not yet tested in silicon | the FPGA prototype runs the same RTL; silicon testing after the shuttle | not yet measured |

With more time, I would like to write a device-side (target) I2C program, JTAG and PS/2, run a full CAN FD node using `CTL BAUD`, and measure how fast the chip really runs on silicon compared with the slow-corner prediction.

## 9. Reproduce

```
cd test && make                    # 41 cocotb tests on the hand-written Verilog
cd test && make HARDCAML=chip      # the same tests on the Hardcaml-generated chip
cd test && make HARDCAML=taped     # the pin-level suite on the taped-out src/hardcaml_chip.v
python -m pytest sw/test_tools.py  # 10 tests: assembler, CAN and motor helpers, virtual board
sh formal/run.sh                   # property proofs (FIFO, pin isolation)
sh formal/equiv_hc.sh project $(python3 formal/hc_names.py hardcaml/build/project.v)   # Hardcaml == Verilog
python sw/pe.py --sim can          # a demo on the golden model, no hardware
```

## 10. Use of AI

I used AI heavily on this project, and the git history makes that plain — most commits were authored with Claude (Anthropic's Claude Code). Rather than blur that, here is exactly who did what.

**What I decided, which the AI did not.** The project started from my own problem on the NUS Mars Rovers team, where I design the power boards and work on the motor CAN bus. The architectural calls were mine: the PIO-like engine model, cutting from four engines to three to fit the 8x4 tiles, making configuration and program memory write-only to save area, adding the serial unit back because it made every program shorter, and rating the chip at 40 MHz signed off at the slow corner instead of a prettier typical-corner figure. I chose the protocols and the demos.

**The hardware was mine.** Every bit of lab work — wiring the Gowin board and the ESP32 bridge, the rover's CAN bus to a real CubeMars motor, the INA228 power monitor, the SD card, cutting and soldering a USB-C cable for the keyboard demo — and every piece of bench debugging: finding the missing D+ jumper with a logic probe, the INA228 bus timeout, the Windows re-enumeration storm that needed a replug, the taped SD-adapter contacts. That is where most of the real time went, and none of it is something an AI could have done for me.

**What the AI did.** Claude drafted most of the RTL, the Hardcaml port, the protocol programs, the golden model, the cocotb tests, the formal flow, and large parts of this write-up, from my direction and decisions. I treated its output as a strong first draft to be checked, not a finished answer.

**How I checked it.** I did not take generated code on trust — the verification stack in §6 is there partly for this. The golden model and the RTL are compared on every clock; the formal proofs are run against planted bugs; and, most of all, the demos run against real third-party devices and instruments (a real SD card, a real INA228, a real motor, a Windows laptop and a phone enumerating the USB device, PCAN-View reading the CAN bus) — independent checks that self-consistent AI code cannot fake.

## References

1. Jane Street. *Protocol emulator ASIC competition.* blog.janestreet.com/protocol-emulator-asic-competition
2. Jane Street. *Hardcaml.* github.com/janestreet/hardcaml
3. Raspberry Pi Ltd. *RP2040 Datasheet*, chapter 3 (PIO).
4. K. O'Connor. *can2040: software CAN bus for RP2040.* github.com/KevinOConnor/can2040
5. sekigon-gonnoc. *Pico-PIO-USB.* github.com/sekigon-gonnoc/Pico-PIO-USB
6. K.-T. Cho and K. G. Shin. *Error Handling of In-vehicle Networks Makes Them Vulnerable.* ACM CCS 2016 (the bus-off attack).
7. Robert Bosch GmbH. *CAN Specification, Version 2.0*, 1991.
8. NXP Semiconductors. *UM10204: I2C-bus specification and user manual.*
9. Arm Ltd. *ARM Debug Interface Architecture Specification ADIv5* (Serial Wire Debug).
10. Tiny Tapeout. tinytapeout.com, and the IHP SG13 open PDK.
11. LibreLane / OpenROAD and Yosys: the open-source synthesis and place-and-route flow.
12. cocotb: Python verification framework.
