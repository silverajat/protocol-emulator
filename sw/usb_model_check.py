"""The chip as a low-speed USB keyboard, checked against a USB host model (no hardware).

A pin-level low-speed host (like a laptop or phone USB port) enumerates the chip the way Windows
does (reset, GET_DESCRIPTOR, reset, SET_ADDRESS, ..., SET_CONFIGURATION, the HID requests) and
then polls the keyboard endpoint. The chip runs usb_dev_rx.pio + usb_dev_tx.pio on the golden
model; the laptop side is pemu.usb.Keyboard, the same code that drives the real board.

    python3 usb_model_check.py            # enumerate, then type a line
    python3 usb_model_check.py --ppm 8000 # host clock 0.8% off (the chip must follow it)
"""

import argparse
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from pemu import usb  # noqa: E402
from pemu.board import ModelBoard  # noqa: E402
from pemu.host import Host  # noqa: E402

CLK = 27_000_000
LEVEL = {(0, 1): 'J', (1, 0): 'K', (0, 0): '0', (1, 1): '1'}


class Fail(Exception):
    pass


class UsbHost:
    """A low-speed USB host at pin level, one call per chip clock."""

    def __init__(self, ppm=0, log=print, retries=3000, flow='windows', reset_bits=15000):
        self.flow = flow
        self.reset_bits = reset_bits     # 15000 = 10 ms, as a real host
        self.bit = CLK / 1.5e6 * (1 + ppm * 1e-6)
        self.t = 0.0                 # fractional clock for bit edges
        self.drive = None            # None or (dp, dm)
        self.line = (0, 1)
        self.log = log
        self.retries = retries
        self.addr = 0
        self.nak = 0
        self.gaps = []
        self.result = None
        self.attached = False        # the cable is plugged in once the laptop has set the chip up
        self.g = self.main()

    def clock(self, dp, dm):
        self.line = (dp, dm)
        try:
            self.drive = next(self.g)
        except StopIteration:
            self.drive = None
            self.g = iter(lambda: None, 0)

    # -- wire primitives (generators: one yield per clock)
    def _clocks(self, nbits):
        self.t += nbits * self.bit
        n = int(self.t)
        self.t -= n
        return n

    def send(self, levels):
        for lv in levels:
            d = {'J': (0, 1), 'K': (1, 0), '0': (0, 0)}[lv]
            for _ in range(self._clocks(1)):
                yield d                       # the EOP's J is driven for one bit, then released

    def idle(self, nbits):
        for _ in range(self._clocks(nbits)):
            yield None

    def receive(self, timeout_bits=16):
        """Wait for a packet; returns its levels from SYNC on, or None on timeout."""
        n = 0
        while LEVEL[self.line] == 'J':
            n += 1
            if n > timeout_bits * self.bit:
                return None
            yield None
        self.gaps.append(n / self.bit)        # turnaround: our EOP's end to the answer's SYNC
        levels, now, nxt, last = [], 0, self.bit / 2, LEVEL[self.line]
        while True:
            cur = LEVEL[self.line]
            if cur != last:                       # every edge re-centres the sampling
                nxt, last = now + self.bit / 2, cur
            if now >= nxt:
                levels.append(cur)
                nxt += self.bit
                if levels[-2:] == ['0', '0'] or len(levels) > 200:
                    break
            now += 1
            yield None
        while LEVEL[self.line] != 'J':
            yield None
        return levels

    # -- transactions
    def token(self, pid, ep=0):
        yield from self.send(usb.line_levels(usb.PID[pid], token=(self.addr, ep), lead_j=0))

    def handshake(self, pid):
        yield from self.idle(3)
        yield from self.send(usb.line_levels(usb.PID[pid], lead_j=0))

    def setup(self, req):
        for _ in range(5):
            yield from self.idle(4)
            yield from self.token('SETUP')
            yield from self.idle(3)
            yield from self.send(usb.line_levels(usb.PID['DATA0'], req, lead_j=0))
            r = yield from self.receive()
            d = r and usb.decode_levels(r)
            if d and d[0] == usb.PID['ACK']:
                return
            self.log(f'    host: SETUP not ACKed ({r}), retry')
        raise Fail('SETUP never ACKed')

    def in_packet(self, ep=0, expect=None):
        """IN until the device answers with data (NAKs are retried). Returns (pid, payload)."""
        for k in range(self.retries):
            yield from self.idle(4 if k == 0 else 20)
            if k and k % 40 == 0:
                yield from self.keepalive()
            yield from self.token('IN', ep)
            r = yield from self.receive()
            if r is None:
                raise Fail(f'IN ep{ep}: no answer')
            d = usb.decode_levels(r)
            if d is None:
                raise Fail(f'IN ep{ep}: bad packet {r}')
            pid, bits = d
            if pid == usb.PID['NAK']:
                self.nak += 1
                continue
            if pid == usb.PID['STALL']:
                return 'STALL', None
            pl = usb.data_payload(bits)
            if pl is None:
                raise Fail(f'IN ep{ep}: CRC error {usb.PID_NAME.get(pid)}')
            if expect is not None and pid != usb.PID[expect]:
                raise Fail(f'IN ep{ep}: {usb.PID_NAME.get(pid)}, expected {expect}')
            yield from self.handshake('ACK')
            return usb.PID_NAME[pid], pl
        raise Fail(f'IN ep{ep}: NAK forever')

    def out_zlp(self):
        yield from self.idle(4)
        yield from self.token('OUT')
        yield from self.idle(3)
        yield from self.send(usb.line_levels(usb.PID['DATA1'], b'', lead_j=0))
        r = yield from self.receive()
        d = r and usb.decode_levels(r)
        if not d or d[0] != usb.PID['ACK']:
            raise Fail(f'status OUT not ACKed: {r}')

    def control_read(self, req, cut_after=None, status=True):
        yield from self.setup(req)
        want, data, tog = req[6] | req[7] << 8, b'', 'DATA1'
        while len(data) < want:
            pid, pl = yield from self.in_packet(0, expect=tog)
            if pid == 'STALL':
                return None
            data += pl
            tog = 'DATA0' if tog == 'DATA1' else 'DATA1'
            if len(pl) < 8 or (cut_after and len(data) >= cut_after):
                break
        if status:
            yield from self.out_zlp()
        return data

    def control_write(self, req):
        yield from self.setup(req)
        pid, pl = yield from self.in_packet(0, expect='DATA1')
        if pl != b'':
            raise Fail(f'status IN: {pl!r}')

    def keepalive(self):
        yield from self.send(['0', '0', 'J'])

    def reset(self):
        yield from self.idle(4)
        yield from self.send(['0'] * self.reset_bits)
        yield from self.idle(self.reset_bits // 10)
        self.addr = 0

    def main(self):
        log = self.log
        while not self.attached:
            yield None
        n = 0
        while n < 3000:                       # attach: D- held high (by the device) for a while
            n = n + 1 if LEVEL[self.line] == 'J' else 0
            yield None
        log('host: a low-speed device attached')
        yield from self.idle(50)
        yield from self.reset()
        # asks for 64 bytes of the device descriptor. Windows stops after the first packet (with
        # or without the status stage), Linux/Android read all 18 bytes
        req = bytes([0x80, 6, 0, 1, 0, 0, 64, 0])
        if self.flow == 'linux':
            d = yield from self.control_read(req)
            assert d == usb.DEVICE_DESC
        else:
            d = yield from self.control_read(req, cut_after=8, status=self.flow == 'windows')
            assert d[:8] == usb.DEVICE_DESC[:8]
        log(f'host: device descriptor (first request) {d.hex()}')
        yield from self.reset()
        yield from self.control_write(bytes([0, 5, 5, 0, 0, 0, 0, 0]))
        self.addr = 5
        log('host: address 5')
        d = yield from self.control_read(bytes([0x80, 6, 0, 1, 0, 0, 18, 0]))
        assert d == usb.DEVICE_DESC, d.hex()
        log(f'host: device descriptor {d.hex()}')
        d = yield from self.control_read(bytes([0x80, 6, 0, 2, 0, 0, 9, 0]))
        d = yield from self.control_read(bytes([0x80, 6, 0, 2, 0, 0, d[2], 0]))
        assert d == usb.CONFIG_DESC
        log(f'host: configuration descriptor, {len(d)} bytes')
        d = yield from self.control_read(bytes([0x80, 6, 2, 3, 0x09, 0x04, 255, 0]))
        log(f'host: product name "{d[2:].decode("utf-16-le")}"')
        yield from self.control_write(bytes([0, 9, 1, 0, 0, 0, 0, 0]))
        log('host: configured')
        yield from self.control_write(bytes([0x21, 0x0A, 0, 0, 0, 0, 0, 0]))       # SET_IDLE
        d = yield from self.control_read(bytes([0x81, 6, 0, 0x22, 0, 0, len(usb.REPORT_DESC) + 64, 0]))
        assert d == usb.REPORT_DESC
        log(f'host: HID report descriptor, {len(d)} bytes. Polling the keyboard...')
        typed, down, tog = '', set(), 'DATA0'
        inv = {v: k for k, v in usb.KEYS.items()}
        while not typed.endswith('!'):
            pid, rep = yield from self.in_packet(1, expect=tog)
            tog = 'DATA0' if tog == 'DATA1' else 'DATA1'
            keys = {(k, rep[0]) for k in rep[2:] if k}
            for k in keys - down:
                typed += inv[k]
            down = keys
        self.result = typed
        log(f'host: typed "{typed}" ({self.nak} NAKs on the way)')


class UsbBoard(ModelBoard):
    """ModelBoard with the host model on uio0 (D-) and uio1 (D+): 1.5k pull-up on D- (the
    device's), 15k pull-downs (the host's)."""

    def __init__(self, host, record=False, **kw):
        self.trace = [] if record else None   # per clock: inputs and outputs, for the RTL replay
        super().__init__(jumper_67=False, **kw)
        self.usb = host
        self.conflicts = 0           # both sides driving a line
        self.fights = 0              # ... to different levels
        self.clocks = 0

    def _pins(self):
        ui, uio = super()._pins()
        c = self.core
        lines = []
        att = (c.uio_oe & c.uio_out) >> usb.ATTACH & 1    # the 1.5k pull-up hangs from ATTACH
        for pin, pull in ((usb.DP, 0), (usb.DM, att)):
            dev = c.uio_oe >> pin & 1
            host = self.usb.drive is not None
            if dev and host:
                self.conflicts += 1
                self.fights += (c.uio_out >> pin & 1) != self.usb.drive[0 if pin == usb.DP else 1]
            if dev:
                v = c.uio_out >> pin & 1
            elif host:
                v = self.usb.drive[0 if pin == usb.DP else 1]
            else:
                v = pull
            lines.append(v)
            uio = (uio & ~(1 << pin)) | (v << pin)
        self._lines = lines
        return ui, uio

    def run(self, n, **bus):
        rd = 0
        for i in range(n):
            ui, uio = self._pins()
            kw = bus if i == 0 else {}
            pop = None
            if not kw and self.mask:
                # stream mode, as the bridge does it: a bus read of an RXF that has data (pops it)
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
            self.usb.clock(*self._lines)
            self.clocks += 1
        return rd

def scenario(text='hello from my chip!', ppm=0, gap=2000, flow='windows', reset_bits=15000, log=print,
             record=False, max_clocks=60_000_000):
    """Run the whole thing on the model. Returns (host, board)."""
    host = UsbHost(ppm=ppm, log=log, flow=flow, reset_bits=reset_bits)
    board = UsbBoard(host, record=record, cycles_per_transfer=gap)
    kb = usb.Keyboard(Host(board), CLK, log=log, now=lambda: board.clocks / CLK, quiet=0.01, settle=0.0002)
    kb.start()
    kb.type(text)
    board.stream_on(1)
    host.attached = True
    while host.result is None:
        kb.feed([w for e, w in board.poll_stream(0.0005)])
        kb.service()
        if board.clocks > max_clocks:
            raise Fail('timeout')
    return host, board


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--ppm', type=int, default=0, help='host clock error')
    ap.add_argument('--gap', type=int, default=2000, help='laptop link latency, chip clocks per transfer')
    ap.add_argument('--text', default='hello from my chip!')
    ap.add_argument('--flow', default='windows', choices=['windows', 'linux', 'abrupt'],
                    help='how the host reads the first descriptor')
    ap.add_argument('-q', action='store_true')
    a = ap.parse_args()
    log = (lambda *x: None) if a.q else print
    t0 = time.time()
    host, board = scenario(a.text, a.ppm, a.gap, a.flow, log=log)
    ok = host.result == a.text
    print(f'{"PASS" if ok else "FAIL"}: typed "{host.result}", {board.clocks / CLK * 1e3:.0f} ms of bus, '
          f'{host.nak} NAKs, {board.conflicts} line-clocks with both sides driving ({board.fights} to different levels), '
          f'turnaround {min(host.gaps):.1f}-{max(host.gaps):.1f} bit times, {time.time() - t0:.0f} s')
    return 0 if ok and not board.fights else 1


if __name__ == '__main__':
    sys.exit(main())
