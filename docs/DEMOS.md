# Demos

What has run on real hardware, and what has only run on the model. On the LED board an FPGA (Gowin
GW2AR-18) plays the chip at 27 MHz from the same RTL; an ESP32-C3 bridges the chip's SPI host port to
a laptop. Every hardware row links to the logs it produced.

## On real hardware

| Demo | What it shows | Evidence |
|---|---|---|
| **Protocol speedrun** (`pe.py speedrun`) | 9 protocols one after another on the same pins, each checked on the spot: UART, CAN (two engines as two nodes), Manchester, SPI, DMX512, CRC-32, servo pulses identified by the edge recorder, auto-baud UART, RGB PWM | filmed; 9/9 |
| **CAN bus discovery** (`sw/rover/bus_discover.py`) | plugged into the rover's steering bus listen-only, the chip finds the bit rate (250 kbit/s) and names the device on it (CubeMars motor, driver ID 116) | [bench/rover_2026-12-09/discover_console.txt](../bench/rover_2026-12-09/discover_console.txt) |
| **Steering a real motor** (`sw/rover/servo_wiggle.py`) | the chip commands a CubeMars AK45-36 (servo mode, extended frames, 250 kbit/s) and logs its replies | [servo_log_1796795810.csv](../bench/rover_2026-12-09/) |
| **IR in, CAN out** (`sw/rover/servo_remote.py`) | a projector's IR remote, decoded by one engine, steers the motor through another | [remote_log_1796796041.csv](../bench/rover_2026-12-09/) |
| **The chip is a motor** (`sw/rover/servo_emu.py`) | the chip answers as "motor 117" to PCAN-View (a commercial CAN tool, PEAK PCAN-USB), obeys its commands, injects faults (offline, error status), and with `--mirror 116` passes the commands on to the real wheel | [emu_take2_console.txt, emu_mirror_take_console.txt](../bench/rover_2026-12-09/) |
| **Room lights + power** (`sw/lights_power.py`) | three engines at once: NEC IR receiver, 115-LED WS2812 strip, I2C to an INA228 measuring the strip's current | [bench/lights_2026-12-09/](../bench/lights_2026-12-09/) |
| **SPI to an SD card** (`pe.py sdcard`) | SD start-up over SPI (CMD0, CMD8, ACMD41, CMD58), then the card's CID and CSD: a SanDisk 32 GB SDHC, made 2020-02 (read-only) | [bench/sdcard_2026-12-10/](../bench/sdcard_2026-12-10/) |
| **USB keyboard** (`pe.py usbkbd`) | the chip enumerates as a low-speed USB HID keyboard on Windows and on a Samsung phone, and types (see the split of work below) | [bench/usb_2026-12-10/](../bench/usb_2026-12-10/) |

### USB: what the chip does and what the laptop does

USB uses 63 of the 64 program words (`usb_dev_rx.pio` 41, `usb_dev_tx.pio` 22). Everything with a
deadline happens on the chip: it recovers the bit clock, classifies each packet from the raw NRZI
levels (token / DATA / handshake, IN vs SETUP vs OUT), finds the end of packet, and answers on its own
within the turnaround time (ACK for a DATA packet; for an IN token the pre-loaded packet, else NAK),
measured at 2.0-3.0 bit times in `sw/usb_model_check.py`. Two engines drive D+ and D- in lockstep and
the device attaches itself by raising its own pull-up.

The laptop does what has no deadline, as a USB device's firmware would: it answers the host's requests
(descriptors, SET_ADDRESS, ...) by pre-computing the next packet (NRZI coding, bit stuffing, CRC16) and
loading it; the chip NAKs the host until it is there. Limits: the chip does not check the token's
address or endpoint, or the CRC of what it receives, and it ACKs every DATA packet. The chip's bit
stuffer follows USB's rule but works on the bits as sent, and USB stuffs before NRZI coding, so the
stuffing is done on the laptop here.

## On the model only (so far)

| Demo | Status |
|---|---|
| I2S microphone (`pe.py mic`, `i2s_mic.pio`) | exact against an ICS-43434 model and replayed into the RTL (`test/test_mic.py`); the LED board's FPGA image that connects the mic is built, first board run pending |
| Protocol detective (`pe.py detect`) | classifier tested on recorded and generated waveforms; on the board it has identified the IR remote (no committed log yet) |
| Hardware lockstep (`pe.py lockstep`) | in simulation the RTL and the model agree on every pin change (`test_more.lockstep_with_model`); board run pending |
| 1-Wire, SWD, DMX512 receive side, Manchester at speed, CAN FD rate switch | tested against device models in cocotb; no device on hand |
| Three buses on one clock (CAN + INA228 + MCP3208, `test/test_bench.py`) | the bench as first planned; tested against models, not built (the MCP3208 was never wired) |
| CAN error-frame injection (`pe.py canfault`, `can_fault.pio`) | sends a frame with a deliberately wrong CRC so receivers reject it; bench run with the lab's PCAN dongle planned |
| CAN targeted bus-off attack (`pe.py canbusoff`, `can_busoff.pio`) | drives dominant over one chosen identifier's recessive bits to force that transmitter error-passive then bus-off, leaving other IDs untouched; verified on the taped-out RTL in `test/test_canbusoff.py` (selective injection: target hit, other IDs untouched) and on the golden model in `sw/can_attack_check.py` (the 32-hit bus-off trajectory from CAN's error-counter rules); bench run with PCAN planned. Only ever on a bus you own. |

## Try it without hardware

`docs/playground.html` runs the golden model in the browser, and every `pe.py` demo runs on the model
with `--sim`.
