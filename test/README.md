# Tests

cocotb tests for the Protocol Emulator, run with Icarus Verilog (`make`). See
[../docs/VERIFICATION.md](../docs/VERIFICATION.md) for what each layer checks.

| File | What |
|---|---|
| `test.py` | host SPI port, registers, program memory, FIFOs, UART between engines |
| `test_buses.py` | I2C (INA228 model, NACK, clock stretching) and SPI (MCP3208 model) |
| `test_can.py` | CAN receive/ACK, transmit, arbitration, stuffing, bad CRC, an emulated motor |
| `test_bench.py` | three buses at once on one clock; the IR-remote rover bench |
| `test_more.py` | WS2812, 1-Wire, Manchester, NEC IR, SWD, DMX512, CRC-32, servo, detective, lockstep, auto-baud, CAN FD rate switch |
| `test_diff.py` | random programs and configs: RTL and golden model compared on every clock |
| `test_usb.py` | a whole USB enumeration and typing session, replayed into the RTL clock by clock |
| `test_mic.py` | the I2S microphone program, replayed into the RTL clock by clock |
| `test_canbusoff.py` | the targeted CAN bus-off attack on the RTL: dominant injected on one identifier, other IDs untouched |
| `test_ps2.py` | PS/2 host reading scan codes, sampled on the device's own clock, on the RTL |
| `test_jtag.py` | JTAG master walking the TAP to Shift-DR and reading a target's 32-bit IDCODE, on the RTL |

```
make                                 # all of them on the hand-written RTL (src/)
make HARDCAML=taped COCOTB_TEST_MODULES=test,test_buses,test_can,test_bench,test_more,test_canbusoff,test_ps2,test_jtag
                                     # the pin-level tests on the taped-out file (src/hardcaml_chip.v)
make GATES=yes                       # gate level (needs the hardened netlist)
```
