# SPDX-FileCopyrightText: © 2026 Rajat Gupta
# SPDX-License-Identifier: Apache-2.0
#
# JTAG IDCODE master (sw/programs/jtag_idcode.pio) on the RTL. A bit-level JTAG TAP model sits on
# TCK/TMS/TDO; the chip resets it to Test-Logic-Reset, walks it to Shift-DR and clocks 32 bits out
# of the IDCODE data register, LSB first, sampling TDO on each TCK. The TAP presents the known
# IDCODE (0x2BA01477, the value devices.py's SwdTarget uses) on TDO, and the chip reads it back out
# of its RX FIFO. Confirms the program works on the taped-out logic, not just the golden model
# (sw/jtag_check.py).

import os

import cocotb
from cocotb.triggers import ClockCycles, FallingEdge

from chip import setup, prog, R
from devices import PinBus
from pemu import EngineConfig

TCK = 0                  # output-space index of TCK (uio0); SET data bit 0
TMS = 1                  # TMS (uio1); SET data bit 1
TDO = 2                  # TDO (uio2); IN_BASE, the target drives it
IDCODE = 0x2BA01477      # matches devices.py SwdTarget
GL = os.environ.get('GATES') == 'yes'

# Standard JTAG TAP next-state table: NEXT[state][tms].
NEXT = {
    'tlr':    ('rti',     'tlr'),
    'rti':    ('rti',     'seldr'),
    'seldr':  ('capdr',   'selir'),
    'capdr':  ('shiftdr', 'exit1dr'),
    'shiftdr': ('shiftdr', 'exit1dr'),
    'exit1dr': ('pausedr', 'updatedr'),
    'pausedr': ('pausedr', 'exit2dr'),
    'exit2dr': ('shiftdr', 'updatedr'),
    'updatedr': ('rti',    'seldr'),
    'selir':  ('capir',   'tlr'),
    'capir':  ('shiftir', 'exit1ir'),
    'shiftir': ('shiftir', 'exit1ir'),
    'exit1ir': ('pauseir', 'updateir'),
    'pauseir': ('pauseir', 'exit2ir'),
    'exit2ir': ('shiftir', 'updateir'),
    'updateir': ('rti',    'seldr'),
}


def jtag_cfg():
    return EngineConfig(clkdiv=4, set_base=TCK, set_cnt=2, in_base=TDO, in_shr=True)


class JtagTarget:
    """A JTAG TAP (as in a real device's boundary-scan port): presents IDCODE on TDO, the reset
    default. Samples TMS on each rising TCK, walks the TAP state machine, and shifts the DR out
    LSB first in Shift-DR. Drives TDO push-pull (the chip tri-states uio2)."""

    def __init__(self, bus, tck, tms, tdo, idcode=IDCODE):
        self.bus, self.tck, self.tms, self.tdo = bus, tck, tms, tdo
        self.idcode = idcode
        self.state = 'tlr'
        self.dr = idcode
        bus.dev_drive[tdo] = idcode & 1
        cocotb.start_soon(self._run())

    async def _run(self):
        d = self.bus.dut
        prev = 0
        while True:
            await FallingEdge(d.clk)
            tck = self.bus.get(self.tck)
            if tck and not prev:                       # rising edge
                tms = self.bus.get(self.tms)
                if self.state == 'shiftdr':
                    self.dr >>= 1                      # TDI tied: shift a 0 into bit 31
                self.state = NEXT[self.state][tms]
                if self.state == 'capdr':
                    self.dr = self.idcode              # parallel-load IDCODE
            prev = tck
            if self.state in ('capdr', 'shiftdr', 'exit1dr'):
                self.bus.dev_drive[self.tdo] = self.dr & 1
            else:
                self.bus.dev_drive.pop(self.tdo, None)


@cocotb.test(skip=GL)
async def jtag_reads_idcode(dut):
    chip = await setup(dut)
    bus = PinBus(dut, chip)
    JtagTarget(bus, TCK, TMS, TDO)
    await chip.load(0, jtag_cfg(), prog('jtag_idcode', 0))
    await chip.write(R.CTRL, 0x1)                       # enable engine 0

    got = None
    for _ in range(400):                               # poll RXF while the master clocks the TAP
        if not (await chip.read(R.STATUS)) & 1:        # bit 0 = engine-0 RX FIFO empty
            got = await chip.read(R.RXF(0))
            break
        await ClockCycles(dut.clk, 200)

    dut._log.info(f'jtag read IDCODE 0x{got:08X}' if got is not None else 'jtag read nothing')
    assert got == IDCODE, f'read {got:#x} != IDCODE {IDCODE:#x}' if got is not None else 'no IDCODE pushed'
