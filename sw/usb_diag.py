"""USB wiring check: records every edge on D- (uio0, J3 pin 3) and D+ (uio1, J3 pin 4) while you
plug the USB cable in, and says what it sees.

    python sw/usb_diag.py [--seconds 15]

Low-speed USB has edges a multiple of 667 ns apart (18 clocks at 27 MHz); full speed (what a
host tries if the 1.5k pull-up is on D+ instead of D-) is 8x faster. Idle J is D- high, D+ low.
"""

import argparse
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from pemu import assemble, EngineConfig  # noqa: E402
from pemu import config as R  # noqa: E402
from pemu.host import Host, BridgeLink  # noqa: E402

CLK = 27_000_000


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--seconds', type=float, default=15)
    ap.add_argument('--port')
    a = ap.parse_args()
    from pe import find_port
    link = BridgeLink(a.port or find_port())
    time.sleep(0.2)
    link.ser.reset_input_buffer()
    h = Host(link)
    p = assemble(open(os.path.join(os.path.dirname(__file__), 'programs', 'edge_capture.pio')).read(), 0)
    h.write(R.CTRL, 0)
    h.load(0, EngineConfig(in_base=0).for_program(p), p)
    h.load(1, EngineConfig(in_base=1).for_program(p), None)
    pins = h.read(R.PINS)
    print(f'idle before: D- (J3 pin 3) = {pins & 1}, D+ (J3 pin 4) = {pins >> 1 & 1}   '
          '(nothing plugged: both 1 from the board pull-ups; a low-speed device on a host: D- 1, D+ 0)')
    link.stream_on(3)
    h.write(R.CTRL, 0x33)
    print(f'recording both lines for {a.seconds:.0f} s: UNPLUG and PLUG the USB cable now')
    t = {0: [], 1: []}
    end = time.time() + a.seconds
    while time.time() < end and len(t[0]) + len(t[1]) < 20000:
        for e, w in link.poll_stream(0.02):
            t[e].append(w)
    link.stream_on(0)
    h.write(R.CTRL, 0)
    pins = h.read(R.PINS)
    print(f'idle after:  D- = {pins & 1}, D+ = {pins >> 1 & 1}')
    for e, name in ((0, 'D- (J3 pin 3, white)'), (1, 'D+ (J3 pin 4, green)')):
        ts = t[e]
        gaps = [(b - a_) & 0xFFFFFFFF for a_, b in zip(ts, ts[1:])]
        short = [g for g in gaps if g < 2000]
        if not ts:
            print(f'{name}: no edges at all')
            continue
        bits = [g / 18 for g in short]
        on_grid = sum(abs(b - round(b)) < 0.25 and b >= 0.75 for b in bits)
        fast = sum(g < 9 for g in short)
        print(f'{name}: {len(ts)} edges; {len(short)} gaps inside packets, shortest {min(short) if short else "-"} '
              f'clocks; {on_grid} look like low-speed bits, {fast} faster than low speed')
        if short:
            print('   first gaps (clocks): ' + ' '.join(str(g) for g in short[:40]))


if __name__ == '__main__':
    main()
