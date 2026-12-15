"""The PS/2 host receiver (programs/ps2.pio), checked against the chip's golden model (no hardware).

A model PS/2 keyboard drives the CLK and DATA lines with device-to-host frames (start, 8 data LSB
first, odd parity, stop); the chip samples DATA on each CLK falling edge and pushes the byte. We
send a few scan codes and confirm the chip reads each one back.

    python3 ps2_check.py
"""

import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from pemu import config as R  # noqa: E402
from pemu.asm import assemble  # noqa: E402
from pemu.board import ModelBoard  # noqa: E402
from pemu.config import EngineConfig  # noqa: E402
from pemu.host import Host  # noqa: E402

DATA = 0                     # input-space index of the PS/2 DATA line (uio0)
CLK = 1                      # CLK at IN_BASE + 1 (uio1), so the program's WAIT uses pin index 1
HALF = 12                    # model clocks per half PS/2 clock period (well above the 2-flop sync)


def cfg():
    return EngineConfig(serial=True, in_base=DATA, in_shr=True, bt_period=0)


def odd_parity(byte):
    return 1 - (bin(byte).count('1') & 1)      # makes the 8 data + parity bits an odd count of 1s


def frame_bits(byte):
    bits = [0]                                  # start
    bits += [(byte >> i) & 1 for i in range(8)]  # 8 data, LSB first
    bits += [odd_parity(byte), 1]               # odd parity, stop
    return bits


class Keyboard:
    """Drives DATA (uio0) and CLK (uio1) into the core, one frame at a time. Both idle high."""

    def __init__(self, board):
        self.core = board.core
        self.data = 1
        self.clk = 1

    def _hold(self, n):
        for _ in range(n):
            uio_in = 0xFF
            uio_in = (uio_in & ~(1 << DATA)) | (self.data << DATA)
            uio_in = (uio_in & ~(1 << CLK)) | (self.clk << CLK)
            self.core.step(0, uio_in)

    def idle(self, bits=4):
        self.data = self.clk = 1
        self._hold(bits * 2 * HALF)

    def send(self, byte):
        for b in frame_bits(byte):
            self.data = b
            self.clk = 1                         # device sets DATA while the clock is high
            self._hold(HALF)
            self.clk = 0                         # falling edge: the host samples here
            self._hold(HALF)
        self.data = self.clk = 1                 # back to idle
        self._hold(HALF)


def main():
    board = ModelBoard()
    kb = Keyboard(board)
    h = Host(board)
    p = assemble(open(os.path.join(os.path.dirname(__file__), 'programs', 'ps2.pio')).read(), 0)
    h.write(R.CTRL, 0)
    h.load(0, cfg().for_program(p), p)
    h.write(R.CTRL, 0x1)

    codes = [0x1C, 0x32, 0x21, 0x23, 0x5A]       # 'a', 'b', 'c', 'd', Enter (PS/2 set-2 scan codes)
    got = []
    kb.idle()
    for c in codes:
        kb.send(c)
        while not (h.read(R.STATUS) & 1):        # bit 0 = engine-0 RX FIFO empty
            got.append(h.read(R.RXF(0)) & 0xFF)

    print('sent: ', ' '.join(f'0x{c:02X}' for c in codes))
    print('read: ', ' '.join(f'0x{c:02X}' for c in got))
    ok = got == codes
    print('PASS' if ok else 'FAIL')
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
