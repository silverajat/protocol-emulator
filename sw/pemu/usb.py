"""Low-speed USB (1.5 Mbit/s): packet coding, and the laptop side of the chip-as-a-keyboard demo.

The chip does the time-critical part on the wire (usb_dev_rx.pio decides ACK / NAK / send within
the turnaround time; usb_dev_tx.pio drives D+ and D-). The laptop answers the host's requests
(descriptors, SET_ADDRESS, ...) by pre-loading the next packet (NRZI coding, bit stuffing and CRC16
done here), and the chip NAKs the host's IN tokens until it is there. The chip has no USB hardware:
its bit stuffer follows USB's rule but works on the bits as sent, and USB stuffs before NRZI coding.
Limits: no check of the token's address or endpoint or of received CRCs; every DATA packet is ACKed.

Line levels: J = idle (low speed: D- high, D+ low), K = the opposite, 0 = SE0 (both low).
"""

from . import config as R
from .config import EngineConfig

PID = dict(OUT=0xE1, IN=0x69, SOF=0xA5, SETUP=0x2D, DATA0=0xC3, DATA1=0x4B,
           ACK=0xD2, NAK=0x5A, STALL=0x1E)
PID_NAME = {v: k for k, v in PID.items()}
SYNC = [0, 0, 0, 0, 0, 0, 0, 1]

# chip pins (uio): D- and D+ next to each other (the RX engine reads them as a pair); ATTACH
# carries the 1.5k pull-up to D- (J3 pin = uio + 3: D- 3, D+ 4, ATTACH 8; GO/K1/K2 stay unconnected)
DM, DP, GO, K1, K2, ATTACH = 0, 1, 2, 3, 4, 5


# ---------------------------------------------------------------- coding

def bits_lsb(data):
    return [(b >> i) & 1 for b in data for i in range(8)]


def crc5(bits):
    c = 0x1F
    for b in bits:
        fb = b ^ (c >> 4 & 1)
        c = ((c << 1) & 0x1F) ^ (0x05 if fb else 0)
    return [(~c >> (4 - i)) & 1 for i in range(5)]          # sent MSB of the remainder first


def crc16(data):
    c = 0xFFFF
    for b in bits_lsb(data):
        fb = b ^ (c >> 15 & 1)
        c = ((c << 1) & 0xFFFF) ^ (0x8005 if fb else 0)
    c = ~c & 0xFFFF
    return [(c >> (15 - i)) & 1 for i in range(16)]


def packet_bits(pid, payload=None, token=None):
    """Unstuffed bits after SYNC: PID, then token fields or data + CRC16 (or nothing)."""
    bits = bits_lsb([pid])
    if token is not None:
        addr, ep = token
        f = [(addr >> i) & 1 for i in range(7)] + [(ep >> i) & 1 for i in range(4)]
        bits += f + crc5(f)
    elif payload is not None:
        bits += bits_lsb(payload) + crc16(payload)
    return bits


def line_levels(pid, payload=None, token=None, lead_j=3):
    """The packet as line levels: J lead, SYNC, stuffed NRZI bits, EOP (SE0, SE0, J)."""
    raw = SYNC + packet_bits(pid, payload, token)
    out, run, lvl = [], 0, 'J'
    for b in raw:
        if b:
            out.append(lvl)
            run += 1
            if run == 6:                      # stuff a 0: a transition
                lvl = 'K' if lvl == 'J' else 'J'
                out.append(lvl)
                run = 0
        else:
            lvl = 'K' if lvl == 'J' else 'J'
            out.append(lvl)
            run = 0
    return ['J'] * lead_j + out + ['0', '0', 'J']


def decode_levels(levels):
    """Line levels from SYNC onwards (no lead) -> (pid, unstuffed bits after the PID), or None."""
    bits, prev, run, i = [], 'J', 0, 0
    for lv in levels:
        if lv == '0':
            break
        b = 1 if lv == prev else 0
        prev = lv
        if run == 6:
            if b != 0:
                break                         # stuff error: the end (an RX capture runs on into SE0)
            run = 0
            continue
        bits.append(b)
        run = run + 1 if b else 0
    if len(bits) < 16 or bits[:8] != SYNC:
        return None
    pid = sum(b << i for i, b in enumerate(bits[8:16]))
    if (pid & 0xF) != (~pid >> 4 & 0xF):
        return None
    return pid, bits[16:]


def data_payload(bits, lengths=range(8, -1, -1)):
    """DATA packet bits after the PID -> payload bytes (the longest length whose CRC16 checks)."""
    for n in lengths:
        if len(bits) < 8 * n + 16:
            continue
        data = bytes(sum(bits[8 * k + i] << i for i in range(8)) for k in range(n))
        if bits[8 * n:8 * n + 16] == crc16(data):
            return data
    return None


# ---------------------------------------------------------------- the chip side

def engine_words(levels, line):
    """One TX engine's FIFO words for a packet: header (count - 1 after the first J), levels."""
    assert levels[0] == 'J'
    v = [lv_bit(lv, line) for lv in levels]
    n = len(v) - 2
    bits = [(n >> i) & 1 for i in range(8)] + v
    assert len(bits) <= 128, 'packet longer than the TX FIFO'
    words = []
    for i in range(0, len(bits), 32):
        words.append(sum(b << k for k, b in enumerate(bits[i:i + 32])))
    return words


def lv_bit(lv, line):
    if lv == '0':
        return 0
    if line == 'dp':
        return 1 if lv == 'K' else 0
    return 1 if lv == 'J' else 0


def handshake_word(pid, line):
    v = [lv_bit(lv, line) for lv in line_levels(pid)]          # 22 levels, the first three J
    return sum(b << k for k, b in enumerate(v))


def raw_capture_levels(raw_bits):
    """RX capture (the D- level from SYNC bit 2, of a DATA packet) -> levels from SYNC bit 0."""
    # SYNC bits 0, 1 and PID bits 0, 1 were sampled by jumps: K J ... and K K for a DATA PID
    lv = ['K', 'J'] + ['J' if b else 'K' for b in raw_bits[:6]] + ['K', 'K']
    for b in raw_bits[6:]:
        lv.append('J' if b else 'K')
    return lv


def rx_config(clk_hz):
    per = round(clk_hz / 1.5e6)
    return EngineConfig(serial=True, in_base=DM, jmp_pin=DM, resync_pin=DM, resync_edge=3,
                        set_base=GO, set_cnt=4, in_shr=True, out_shr=True, autopush=True,
                        bt_period=per, bt_point=per // 2)


def tx_config(clk_hz, pin):
    per = round(clk_hz / 1.5e6)
    return EngineConfig(out_base=pin, out_cnt=1, set_base=pin, set_cnt=1, jmp_pin=K1, in_base=K2,
                        out_shr=True, autopull=True, bt_period=per)


# ---------------------------------------------------------------- descriptors (a HID keyboard)

DEVICE_DESC = bytes([18, 1, 0x10, 0x01, 0, 0, 0, 8,
                     0x09, 0x12, 0x01, 0x70,          # idVendor 0x1209 (pid.codes), idProduct 0x7001 (test)
                     0x00, 0x01, 1, 2, 0, 1])         # bcdDevice 1.00, iManufacturer 1, iProduct 2
REPORT_DESC = bytes([
    0x05, 0x01, 0x09, 0x06, 0xA1, 0x01,               # Generic Desktop, Keyboard, Collection (Application)
    0x05, 0x07, 0x19, 0xE0, 0x29, 0xE7, 0x15, 0x00, 0x25, 0x01, 0x75, 0x01, 0x95, 0x08, 0x81, 0x02,  # modifiers
    0x95, 0x01, 0x75, 0x08, 0x81, 0x01,               # reserved byte
    0x95, 0x06, 0x75, 0x08, 0x15, 0x00, 0x25, 0x65, 0x05, 0x07, 0x19, 0x00, 0x29, 0x65, 0x81, 0x00,  # 6 keys
    0xC0])
CONFIG_DESC = bytes([9, 2, 34, 0, 1, 1, 0, 0x80, 50,  # 1 interface, bus powered, 100 mA
                     9, 4, 0, 0, 1, 3, 1, 1, 0,        # HID, boot interface, keyboard
                     9, 0x21, 0x11, 0x01, 0, 1, 0x22, len(REPORT_DESC), 0,
                     7, 5, 0x81, 3, 8, 0, 32])         # EP1 IN, interrupt, 8 bytes, every 32 ms


def string_desc(s):
    b = s.encode('utf-16-le')
    return bytes([2 + len(b), 3]) + b


STRINGS = {0: bytes([4, 3, 0x09, 0x04]), 1: string_desc('Rajat Gupta'),
           2: string_desc('Protocol Emulator chip')}

KEYS = {c: (0x04 + i, 0) for i, c in enumerate('abcdefghijklmnopqrstuvwxyz')}
KEYS.update({c.upper(): (0x04 + i, 0x02) for i, c in enumerate('abcdefghijklmnopqrstuvwxyz')})
KEYS.update({str((i + 1) % 10): (0x1E + i, 0) for i in range(10)})
KEYS.update({' ': (0x2C, 0), '\n': (0x28, 0), '.': (0x37, 0), ',': (0x36, 0), '-': (0x2D, 0),
             '!': (0x1E, 0x02), '?': (0x38, 0x02), ':': (0x33, 0x02), "'": (0x34, 0)})


def text_reports(text):
    """Key reports for a string: one press per character, a release between repeats."""
    out, last = [], None
    for c in text:
        code, mod = KEYS[c]
        if code == last:
            out.append(bytes(8))
        out.append(bytes([mod, 0, code, 0, 0, 0, 0, 0]))
        last = code
    out.append(bytes(8))
    return out


# ---------------------------------------------------------------- the laptop side

class Keyboard:
    """Drives the three engines through `Host` (real board or ModelBoard)."""

    ORIGIN_TX = 42
    NAK_WORD = 0x28000000

    def __init__(self, host, clk_hz, log=print, now=None, quiet=0.3, settle=0.003):
        import time
        self.h, self.clk, self.log = host, clk_hz, log
        self.now = now or time.monotonic
        self.quiet = quiet         # keys only after the host has been quiet on endpoint 0 this long
        self.last_setup = 0.0
        self.settle = settle       # NAK reports this soon after a packet went out may be older
        self.sent_at = -1.0
        self.hid_ready = False     # the host has read the report descriptor
        self.queue = []            # packets (levels) waiting to be pre-loaded, in order
        self.ctrl = False          # a control transfer is under way
        self.address = 0
        self.configured = False
        self.ep1_toggle = 0
        self.reports = []
        self.buf = []              # raw RX bits of the packet being received
        self.asked = False         # the chip NAKed an IN token: the host wants the next packet
        self.fresh = False         # a new control transfer: load its first packet right away
        self.events = []           # (what, detail) for the log / tests

    # -- setup
    def programs(self):
        import os
        from .asm import assemble
        d = os.path.join(os.path.dirname(__file__), '..', 'programs')
        rx = assemble(open(os.path.join(d, 'usb_dev_rx.pio')).read(), 0)
        tx = assemble(open(os.path.join(d, 'usb_dev_tx.pio')).read(), self.ORIGIN_TX)
        assert len(rx.words) <= self.ORIGIN_TX and tx.origin + len(tx.words) <= 64
        return rx, tx

    def start(self):
        rx, tx = self.programs()
        h = self.h
        h.write(R.CTRL, 0)
        h.load(0, rx_config(self.clk).for_program(rx), rx)
        h.load(1, tx_config(self.clk, DP).for_program(tx), tx)
        h.load(2, tx_config(self.clk, DM).for_program(tx), None)      # same program, the D- line
        self.restart()

    def restart(self):
        """All three engines from the top, FIFOs empty, handshake patterns re-loaded."""
        h = self.h
        h.write(R.CTRL, 0x77)                      # restart engines 0-2 together (bit timers in step)
        h.write(R.TXF(1), [handshake_word(PID['NAK'], 'dp'), handshake_word(PID['ACK'], 'dp')])
        h.write(R.TXF(2), [handshake_word(PID['NAK'], 'dm'), handshake_word(PID['ACK'], 'dm')])
        self.queue, self.loaded = [], False

    # -- queueing
    def _load(self, levels):
        h = self.h
        h.write(R.TXF(1), engine_words(levels, 'dp'))
        h.write(R.TXF(2), engine_words(levels, 'dm'))
        h.write(R.TXF(0), [1])                     # last: now the RX engine may send it

    def _idle(self):
        st = self.h.read(R.STATUS)
        return all(st >> (4 * e + 2) & 1 for e in range(3))  # all three TX FIFOs empty

    def data(self, pid, payload):
        self.queue.append(line_levels(pid, payload))

    def control_in(self, data, wlength):
        data = data[:wlength]
        tog = 1
        for i in range(0, max(len(data), 1), 8):
            self.data(PID['DATA1' if tog else 'DATA0'], data[i:i + 8])
            tog ^= 1
        if len(data) < wlength and len(data) % 8 == 0 and len(data):
            self.data(PID['DATA1' if tog else 'DATA0'], b'')
        self.ctrl = True

    def stall(self):
        self.queue.append(line_levels(PID['STALL']))

    # -- requests
    def setup(self, s):
        rt, req, val, idx, ln = s[0], s[1], s[2] | s[3] << 8, s[4] | s[5] << 8, s[6] | s[7] << 8
        self.events.append(('setup', s.hex()))
        self.last_setup = self.now()
        self.queue = []
        if self.loaded and not self._idle():         # a packet for a transfer the host gave up on
            self.restart()
        if rt == 0x80 and req == 6:
            kind, i = val >> 8, val & 0xFF
            d = {1: DEVICE_DESC, 2: CONFIG_DESC}.get(kind) if kind != 3 else STRINGS.get(i)
            if d is None:
                self.log(f'  GET_DESCRIPTOR {kind}:{i} -> STALL')
                return self.stall()
            self.log(f'  GET_DESCRIPTOR {["", "device", "configuration", "string"][kind]}'
                     f'{" " + str(i) if kind == 3 else ""} ({ln} bytes)')
            return self.control_in(d, ln)
        if rt == 0x81 and req == 6 and val >> 8 == 0x22:
            self.log(f'  GET_DESCRIPTOR HID report ({ln} bytes)')
            self.hid_ready = True
            return self.control_in(REPORT_DESC, ln)
        if rt == 0x80 and req == 0:
            return self.control_in(bytes(2), ln)
        if rt == 0x80 and req == 8:
            return self.control_in(bytes([int(self.configured)]), ln)
        if rt == 0x00 and req == 5:
            self.address = val
            self.log(f'  SET_ADDRESS {val}')
        elif rt == 0x00 and req == 9:
            self.configured, self.ep1_toggle = bool(val), 0
            self.log(f'  SET_CONFIGURATION {val}')
        elif rt == 0x21:
            self.log(f'  HID class request {req:#x}')
        elif rt & 0x80:
            self.log(f'  request {rt:#x}/{req} -> STALL')
            return self.stall()
        self.data(PID['DATA1'], b'')                 # status stage: zero-length DATA1
        self.ctrl = True

    def type(self, text):
        self.reports += text_reports(text)

    # -- the main loop step: feed it the RX words, it keeps the chip loaded
    def feed(self, words):
        for w in words:
            if w == 0:
                if self.buf:
                    self.packet(self.buf)
                self.buf = []
            else:
                self.buf += [(w >> i) & 1 for i in range(32)]

    def packet(self, raw):
        d = decode_levels(raw_capture_levels(raw))
        if d is None:
            self.events.append(('bad', len(raw)))
            return
        pid, bits = d
        pl = data_payload(bits)
        if pl is None:
            self.events.append(('crc', PID_NAME.get(pid)))
            return
        if len(pl) == 8 and pid == PID['DATA0']:
            self.setup(pl)
        else:
            self.events.append(('out', pl.hex()))
            if not pl and self.loaded and not self._idle():
                self.restart()                       # status stage of a read the host cut short:
                self.queue, self.ctrl = [], False    # drop the rest before the host moves on

    def service(self):
        """Keep the chip loaded: the next packet as soon as the last one has gone out."""
        if self.loaded and self._idle():
            self.loaded, self.sent_at = False, self.now()
            if not self.queue:
                self.ctrl = False
        if self.loaded:
            return
        if self.queue:
            self._load(self.queue.pop(0))
        elif (self.configured and self.hid_ready and self.reports and not self.ctrl
              and self.now() - self.last_setup > self.quiet):
            # endpoint 1 (the keyboard): the chip cannot tell IN tokens for EP0 and EP1 apart, so
            # a key report is only queued once the host has stopped sending control requests
            pid = PID['DATA1' if self.ep1_toggle else 'DATA0']
            self.ep1_toggle ^= 1
            self._load(line_levels(pid, self.reports.pop(0)))
        else:
            return
        self.loaded = True
