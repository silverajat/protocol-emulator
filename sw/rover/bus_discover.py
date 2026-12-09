"""Plug into an unknown CAN bus and find out what it is. Listen only: nothing is ever sent.
For each common bit rate, the chip listens 1.5 s (stream mode) and counts frames whose CRC checks out.
The rate with clean frames wins; then it lists who is talking, how often, and guesses what they are."""
import struct, sys, time
from collections import defaultdict
sys.path.insert(0, 'sw')
from pe import find_port
from bench import program, CAN_TX, CAN_RX, CLK_HZ
from pemu import config as R
from pemu.config import EngineConfig
from pemu.host import BridgeLink, Host
from pemu.can import rx_need, decode

link = BridgeLink(find_port()); h = Host(link)
can = program('can', 0)

def listen(rate, secs):
    bit = CLK_HZ // rate
    h.write(R.CTRL, 0)
    h.load(0, EngineConfig(serial=True, monitor=True, out_base=CAN_TX, out_cnt=1, set_base=CAN_TX, set_cnt=1,
                           in_base=CAN_RX, jmp_pin=CAN_RX, resync_pin=CAN_RX, resync_edge=1, bt_period=bit,
                           bt_point=bit * 3 // 4, stuff_n=5, crc_poly=0x4599, crc_width=15, out_shr=True,
                           in_shr=True, autopull=True, autopush=True), can)
    h.write(R.PIN_OD, 1 << CAN_TX)
    h.write(R.CTRL, 0x11)
    link.stream_on(1)
    words, good, bad = [], [], 0
    end = time.time() + secs
    while time.time() < end:
        for e, w in link.poll_stream(0.01):
            if e != 0:
                continue
            words.append(w)
            need = rx_need(words)
            if need and len(words) >= need:
                f = decode(words[:need]); words = words[need:]
                if f.crc_ok:
                    good.append((time.time(), f))
                else:
                    bad += 1
    link.stream_on(0); h.write(R.CTRL, 0)
    return good, bad

print('=== unknown CAN bus: what is it? (listening only, sending nothing) ===', flush=True)
best = None
for rate in (1_000_000, 500_000, 250_000, 125_000):
    good, bad = listen(rate, 1.5)
    total = len(good) + bad
    score = len(good) / total if total else 0
    print(f'  try {rate // 1000:5d} kbit/s : {len(good):3d} clean frames, {bad:4d} garbled', flush=True)
    if good and (best is None or score > best[1]):
        best = (rate, score)
if not best:
    print('no clean frames at any rate: bus silent or not connected'); sys.exit()
rate = best[0]
print(f'\n>>> bus speed is {rate // 1000} kbit/s\n', flush=True)
print(f'listening 5 s at {rate // 1000} kbit/s to see who is talking...', flush=True)
good, bad = listen(rate, 5.0)
by = defaultdict(list)
for t, f in good:
    by[(f.ident, f.ext)].append((t, f))
for (ident, ext), fs in sorted(by.items(), key=lambda kv: -len(kv[1])):
    ts = [t for t, _ in fs]
    period = (ts[-1] - ts[0]) / (len(ts) - 1) * 1000 if len(ts) > 1 else 0
    f = fs[-1][1]
    line = f'  ID 0x{ident:x} ({"29-bit extended" if ext else "11-bit standard"}), {len(fs)} frames, every {period:.0f} ms, data {f.data.hex(" ")}'
    print(line, flush=True)
    if ext and (ident >> 8) == 0x29 and len(f.data) >= 8:
        p, s, c, temp, err = struct.unpack('>hhhbb', f.data[:8])
        print(f'     -> looks like a CubeMars motor in SERVO mode, driver ID {ident & 0xFF}: '
              f'{p / 10:.1f} deg, {s * 10} erpm, {c / 100:.2f} A, {temp} C, error code {err}', flush=True)
print(f'\nsummary: {rate // 1000} kbit/s, {len(by)} talker(s), {len(good)} clean frames in 5 s, {bad} garbled', flush=True)
