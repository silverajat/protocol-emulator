"""The JTAG IDCODE master (programs/jtag_idcode.pio), checked against the chip's golden model.

A model JTAG TAP sits on TCK/TMS/TDO. The chip (as JTAG master) resets the TAP to Test-Logic-Reset,
walks it to Shift-DR and clocks 32 bits out of the IDCODE data register, LSB first, sampling TDO on
each TCK. The TAP clocks the known IDCODE (0x2BA01477, the value test/devices.py's SwdTarget uses)
out on TDO once it reaches Shift-DR. We confirm the chip reads 0x2BA01477 back out of its RX FIFO.

    python3 jtag_check.py
"""

import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from pemu import config as R  # noqa: E402
from pemu.asm import assemble  # noqa: E402
from pemu.board import ModelBoard  # noqa: E402
from pemu.config import EngineConfig  # noqa: E402
from pemu.host import Host  # noqa: E402

TCK = 0                      # output-space index of TCK (uio0); SET data bit 0
TMS = 1                      # TMS (uio1); SET data bit 1
TDO = 2                      # TDO (uio2); IN_BASE, the target drives it
IDCODE = 0x2BA01477          # matches test/devices.py SwdTarget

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


class JtagTap:
    """A minimal JTAG TAP presenting IDCODE on TDO (the reset-default DR). Shifts LSB first."""

    def __init__(self, idcode=IDCODE):
        self.idcode = idcode
        self.state = 'tlr'
        self.dr = idcode

    def posedge(self, tms, tdi=0):
        """Advance on a rising TCK edge: shift when in Shift-DR, then take the TMS transition."""
        if self.state == 'shiftdr':
            self.dr = (self.dr >> 1) | ((tdi & 1) << 31)
        self.state = NEXT[self.state][tms]
        if self.state == 'capdr':
            self.dr = self.idcode          # parallel-load the IDCODE register

    @property
    def tdo(self):
        """TDO presents the DR bit about to shift out while the DR is active, else released (1)."""
        if self.state in ('capdr', 'shiftdr', 'exit1dr'):
            return self.dr & 1
        return 1


def cfg():
    return EngineConfig(clkdiv=4, set_base=TCK, set_cnt=2, in_base=TDO, in_shr=True)


class TapDriver:
    """Steps the golden core while a software TAP watches TCK and drives TDO, as the real device
    (test/devices.py) does on hardware. The chip drives TCK/TMS push-pull; the TAP drives TDO."""

    def __init__(self, core, tap):
        self.core, self.tap = core, tap
        self.prev_tck = (core.uio_out >> TCK) & 1

    def step(self, **bus):
        uio_in = 0xFF                                  # pull-ups high (TDO released reads 1)
        uio_in = (uio_in & ~(1 << TDO)) | (self.tap.tdo << TDO)
        rd = self.core.step(0, uio_in, **bus)
        tck = (self.core.uio_out >> TCK) & 1           # TCK as the chip now drives it
        tms = (self.core.uio_out >> TMS) & 1
        if tck and not self.prev_tck:                  # rising edge
            self.tap.posedge(tms)
        self.prev_tck = tck
        return rd


def main():
    board = ModelBoard()
    h = Host(board)
    p = assemble(open(os.path.join(os.path.dirname(__file__), 'programs', 'jtag_idcode.pio')).read(), 0)
    h.write(R.CTRL, 0)
    h.load(0, cfg().for_program(p), p)                 # load program + config, engine disabled

    tap = JtagTap()
    drv = TapDriver(board.core, tap)
    drv.step(we=True, addr=R.CTRL, wdata=0x1)          # enable engine 0 (one clock, then free-run)
    got = None
    for _ in range(20000):
        drv.step()
        if not board.core.eng[0].rx.empty:             # the IDCODE has been pushed
            break
    got = h.read(R.RXF(0))                             # host reads it back over the register bus

    print(f'target IDCODE: 0x{IDCODE:08X}')
    print(f'chip read:     0x{got:08X}')
    ok = got == IDCODE
    print('PASS' if ok else 'FAIL')
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
