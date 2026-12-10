"""The chip reading an I2S microphone, checked against a model of the ICS-43434 (no hardware).

The mic model answers in the left slot (L/R low): one delay clock after WS falls, then 24 bits MSB
first, changing on SCK falling edges, the right slot left at 0. It plays a known waveform; the
chip's words must decode to exactly those samples.

    python3 mic_model_check.py
"""

import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from pemu import mic  # noqa: E402
from pemu.asm import assemble  # noqa: E402
from pemu.board import ModelBoard  # noqa: E402
from pemu.host import Host  # noqa: E402
from pemu import config as R  # noqa: E402

CLK = 27_000_000


class MicBoard(ModelBoard):
    """ModelBoard with the LED board's mic wiring (fpga/ledboard_top.v) and a mic model."""

    def __init__(self, wave, record=False, **kw):
        self.trace = [] if record else None   # per clock: inputs and outputs, for the RTL replay
        super().__init__(**kw)
        self.wave = wave              # sample index -> 24-bit value
        self.sent = []                # samples the mic put on the wire, in order
        self.sck = self.ws = self.ws_slot = 0
        self.bitn = 99
        self.sd = 0
        self.cur = 0

    def _pins(self):
        ui, uio = super()._pins()
        c = self.core
        mode = (c.uio_oe >> mic.SCK & 1) and (c.uio_oe >> mic.WS & 1) and not (c.uio_oe >> mic.SD & 1)
        sck = mode and (c.uio_out >> mic.SCK & 1)
        ws = mode and (c.uio_out >> mic.WS & 1)
        if sck and not self.sck:                     # rising edge: the mic samples WS
            if ws != self.ws_slot:
                self.ws_slot, self.bitn = ws, 0      # a new slot starts with the delay bit
                if not ws:
                    self.cur = self.wave(len(self.sent)) & 0xFFFFFF
                    self.sent.append(self.cur)
            else:
                self.bitn += 1
        if not sck and self.sck:                     # falling edge: next data bit
            k = self.bitn                            # bits 1..24 of the left slot are the sample
            self.sd = (self.cur >> (24 - (k + 1)) & 1) if not self.ws_slot and 0 <= k < 24 else 0
        self.sck, self.ws = sck, ws
        if mode:
            uio = (uio & ~(1 << mic.SD)) | (self.sd << mic.SD)
        return ui, uio


    def run(self, n, **bus):
        rd = 0
        for i in range(n):
            ui, uio = self._pins()
            kw = bus if i == 0 else {}
            pop = None
            if not kw and self.mask:
                # stream mode as the bridge does it: a bus read of an RXF that has data
                pop = next((e for e, g in enumerate(self.core.eng) if self.mask >> e & 1 and not g.rx.empty), None)
                if pop is not None:
                    kw = dict(re=True, addr=0x10 + 8 * pop + 7)
            rd = self.core.step(ui, uio, **kw)
            if pop is not None:
                self.stream.append((pop, rd))
            if self.trace is not None:
                c = self.core
                self.trace.append((ui, uio, int(kw.get('we', 0)), int(kw.get('re', 0)), kw.get('addr', 0),
                                   kw.get('wdata', 0), rd, c.uio_out, c.uio_oe, c.uo_gp))
        return rd


def scenario(n=40, record=False):
    """Run the mic on the model; returns (ok, board, got)."""
    wave = lambda k: int(3_000_000 * math.sin(2 * math.pi * k / 37) + (k % 7) * 11) & 0xFFFFFF  # noqa: E731
    b = MicBoard(wave, record=record)
    h = Host(b)
    p = assemble(open(os.path.join(os.path.dirname(__file__), 'programs', 'i2s_mic.pio')).read(), 0)
    h.write(R.CTRL, 0)
    h.load(0, mic.config(CLK).for_program(p), p)
    b.stream_on(1)
    h.write(R.CTRL, 0x11)
    got = []
    while len(got) < n:
        got += [mic.sample(w) for e, w in b.poll_stream(0.002)]
    want = [s - (1 << 24) if s & 0x800000 else s for s in b.sent]
    kept = want[0::4][:len(got)]          # the chip keeps frames 0, 4, 8, ...
    return got[:len(kept)] == kept and len(kept) == len(got), b, got


def main():
    ok, b, got = scenario()
    print(f'{"PASS" if ok else "FAIL"}: {len(got)} samples, ' + ('all equal to what the mic sent' if ok else 'mismatch'))
    print(f'about {mic.frame_rate(CLK):.0f} samples a second at {CLK / 1e6:.0f} MHz, SCK {mic.F_SCK / 1e6:.4f} MHz')
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
