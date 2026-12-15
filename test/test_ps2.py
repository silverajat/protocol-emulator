# SPDX-FileCopyrightText: © 2026 Rajat Gupta
# SPDX-License-Identifier: Apache-2.0
#
# PS/2 host receiver (sw/programs/ps2.pio) on the RTL. A model PS/2 keyboard clocks device-to-host
# frames (start, 8 data LSB first, odd parity, stop) onto DATA/CLK, and the chip — sampling DATA on
# each falling edge of the device-driven clock — reads the scan codes back. Confirms the program
# works on the taped-out logic, not just the golden model (sw/ps2_check.py).

import os

import cocotb
from cocotb.triggers import ClockCycles

from chip import setup, prog, R
from pemu import EngineConfig

DATA = 0                 # input-space index of the PS/2 DATA line (uio0)
CLK = 1                  # CLK at IN_BASE + 1 (uio1), so the program's WAIT uses pin index 1
HALF = 16                # clocks per half PS/2 clock period (well above the 2-flop input sync)
GL = os.environ.get('GATES') == 'yes'


def ps2_cfg():
    return EngineConfig(serial=True, in_base=DATA, in_shr=True)


def odd_parity(byte):
    return 1 - (bin(byte).count('1') & 1)


def frame_bits(byte):
    return [0] + [(byte >> i) & 1 for i in range(8)] + [odd_parity(byte), 1]


async def lines(chip, data, clk, n):
    chip.uio = (0xFF & ~0b11) | (clk << CLK) | (data << DATA)
    chip.apply()
    await ClockCycles(chip.dut.clk, n)


async def send(chip, byte):
    for b in frame_bits(byte):
        await lines(chip, b, 1, HALF)        # device sets DATA while the clock is high
        await lines(chip, b, 0, HALF)        # falling edge: the host samples here
    await lines(chip, 1, 1, HALF)            # back to idle


@cocotb.test(skip=GL)
async def ps2_reads_scancodes(dut):
    chip = await setup(dut)
    await chip.load(0, ps2_cfg(), prog('ps2', 0))
    await chip.write(R.CTRL, 0x1)
    await lines(chip, 1, 1, 4 * HALF)        # idle, both lines high

    codes = [0x1C, 0x32, 0x23, 0x5A]         # 'a', 'b', 'c', Enter (PS/2 set-2 scan codes)
    got = []
    for c in codes:
        await send(chip, c)
        while not (await chip.read(R.STATUS)) & 1:   # bit 0 = engine-0 RX FIFO empty
            got.append((await chip.read(R.RXF(0))) & 0xFF)

    dut._log.info(f'ps2 sent {[hex(c) for c in codes]} got {[hex(g) for g in got]}')
    assert got == codes, f'read {got} != sent {codes}'
