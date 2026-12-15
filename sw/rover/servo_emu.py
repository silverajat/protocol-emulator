"""The chip pretends to be a CubeMars motor in servo mode (250 kbit/s, extended frames).
It reports its status every 200 ms (ID 0x2900 + id), obeys position commands (mode 4 and 6) and
velocity commands (mode 3) sent by any controller, and switches faults on a schedule."""
import argparse, csv, struct, sys, time
sys.path.insert(0, 'sw')
from pe import find_port
from bench import program, CAN_TX, CAN_RX, CLK_HZ
from pemu import config as R
from pemu.config import EngineConfig
from pemu.host import BridgeLink, Host
from pemu.can import Frame, tx_words, rx_need, decode

ap = argparse.ArgumentParser()
ap.add_argument('--id', type=int, default=117)
ap.add_argument('--bitrate', type=int, default=250_000)
ap.add_argument('--seconds', type=float, default=90)
ap.add_argument('--mirror', type=int, default=0, help='also pass position commands on to this real motor ID (clamped 0-20 deg)')
ap.add_argument('--script', default='', help='e.g. 40:offline,50:none,60:error,70:none')
args = ap.parse_args()
plan = sorted((float(a), b) for a, b in (x.split(':') for x in args.script.split(',') if x))

link = BridgeLink(find_port()); h = Host(link)
can = program('can', 0)
bit = CLK_HZ // args.bitrate
h.write(R.CTRL, 0)
h.load(0, EngineConfig(serial=True, monitor=True, out_base=CAN_TX, out_cnt=1, set_base=CAN_TX, set_cnt=1,
                       in_base=CAN_RX, jmp_pin=CAN_RX, resync_pin=CAN_RX, resync_edge=1, bt_period=bit,
                       bt_point=bit * 3 // 4, stuff_n=5, crc_poly=0x4599, crc_width=15, out_shr=True,
                       in_shr=True, autopull=True, autopush=True), can)
h.write(R.PIN_OD, 1 << CAN_TX)
h.write(R.CTRL, 0x11)
link.stream_on(1)
t0 = time.time(); last = t0; next_status = t0
pos, vel, target, cap, mode_vel, fault = 0.0, 0.0, 0.0, 4000, None, 'none'
words, rows = [], []
print(f'chip is now motor ID {args.id} (status frames 0x{(0x29 << 8) | args.id:x}); faults: {plan or "none"}', flush=True)
try:
    while time.time() - t0 < args.seconds:
        now = time.time(); dt = now - last; last = now
        while plan and now - t0 >= plan[0][0]:
            fault = plan.pop(0)[1]
            print(f'[{now - t0:5.1f} s] fault -> {fault}', flush=True)
            rows.append(dict(t=round(now - t0, 3), event='fault', value=fault))
        for e, w in link.poll_stream(0.005):
            words.append(w)
            need = rx_need(words)
            if need and len(words) >= need:
                f = decode(words[:need]); words = words[need:]
                if not (f.crc_ok and f.ext and (f.ident & 0xFF) == args.id):
                    continue
                m = f.ident >> 8
                if m in (4, 6) and len(f.data) >= 4:
                    target = struct.unpack('>i', f.data[:4])[0] / 10000
                    if m == 6 and len(f.data) >= 6:
                        cap = max(100, struct.unpack('>h', f.data[4:6])[0] * 10)
                    mode_vel = None
                    print(f'[{now - t0:5.1f} s] command: go to {target:.1f} deg (cap {cap} erpm)', flush=True)
                    if args.mirror:
                        safe = max(0.0, min(20.0, target))
                        h.write(R.TXF(0), tx_words(Frame((6 << 8) | args.mirror, struct.pack('>ihh', int(safe * 10000), 200, 200), ext=True)))
                        print(f'[{now - t0:5.1f} s]   -> passed on to real motor {args.mirror}: {safe:.1f} deg (speed 2000 erpm)', flush=True)
                        rows.append(dict(t=round(now - t0, 3), event='mirror', value=f'{args.mirror} {safe:.1f} deg'))
                elif m == 3 and len(f.data) >= 4:
                    mode_vel = struct.unpack('>i', f.data[:4])[0]
                    print(f'[{now - t0:5.1f} s] command: spin at {mode_vel} erpm', flush=True)
                rows.append(dict(t=round(now - t0, 3), event='command', value=f'{hex(f.ident)} {f.data.hex()}'))
        if fault != 'stuck':
            if mode_vel is not None:
                vel = mode_vel
            else:
                err = target - pos
                vel = max(-cap, min(cap, err * 400))
            pos += vel * 0.009 * dt * (1 if mode_vel is None else 1)
        if now >= next_status:
            next_status += 0.2
            if fault != 'offline':
                code = 1 if fault == 'error' else 0
                data = struct.pack('>hhhbb', int(round(pos * 10)), int(vel / 10), 0, 35, code)
                h.write(R.TXF(0), tx_words(Frame((0x29 << 8) | args.id, data, ext=True)))
                rows.append(dict(t=round(now - t0, 3), event='status', value=f'{pos:.1f} deg {vel:.0f} erpm err {code}'))
except KeyboardInterrupt:
    pass
link.stream_on(0); h.write(R.CTRL, 0)
out = 'emu_log_%d.csv' % int(time.time())
with open(out, 'w', newline='') as fh:
    w = csv.DictWriter(fh, fieldnames=['t', 'event', 'value']); w.writeheader(); w.writerows(rows)
print(f'{len(rows)} rows -> {out}', flush=True)
