"""Steering motor test in CubeMars SERVO mode (the rover's setup: 250 kbit/s, extended frames).
Phase 1: listen 1.5 s, find the motor from its status frames (ID 0x2900 + driver ID).
Phase 2 (only with --move): small back-and-forth turns in position-velocity mode, speed capped,
then back to the start angle. Logs every frame with the chip's timestamps to servo_log.csv."""
import argparse, csv, struct, sys, time
sys.path.insert(0, 'sw')
from pe import find_port
from bench import program, CAN_TX, CAN_RX, CLK_HZ
from pemu import config as R
from pemu.config import EngineConfig
from pemu.host import BridgeLink, Host
from pemu.can import Frame, tx_words, rx_need, decode

ap = argparse.ArgumentParser()
ap.add_argument('--bitrate', type=int, default=250_000)
ap.add_argument('--move', action='store_true')
ap.add_argument('--deg', type=float, default=20.0, help='turn this far each way (output degrees)')
ap.add_argument('--erpm', type=int, default=2000, help='speed cap (electrical RPM)')
ap.add_argument('--hold', type=float, default=2.5, help='seconds at each end')
args = ap.parse_args()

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
t0c = h.read(R.TIME); t0 = time.time()
link.stream_on(1)
words, rows, status, seen = [], [], {}, {}

def pump(dt):
    global words
    end = time.time() + dt
    while time.time() < end:
        for e, w in link.poll_stream(0.01):
            if e != 0:
                continue
            words.append(w)
            need = rx_need(words)
            if need and len(words) >= need:
                f = decode(words[:need]); words = words[need:]
                row = dict(host_s=round(time.time() - t0, 4), chip_s=round(((f.time or 0) - t0c) % (1 << 32) / CLK_HZ, 6),
                           id=hex(f.ident), ext=int(f.ext), ok=int(f.crc_ok), data=f.data.hex())
                if f.crc_ok and f.ext and (f.ident >> 8) == 0x29 and len(f.data) >= 7:
                    p, s, c, temp = struct.unpack('>hhhb', f.data[:7])
                    row.update(motor=f.ident & 0xFF, pos_deg=p / 10, erpm=s * 10, amps=c / 100, temp_c=temp)
                    status[f.ident & 0xFF] = row
                    seen[f.ident & 0xFF] = seen.get(f.ident & 0xFF, 0) + 1
                rows.append(row)

def send(ident, data):
    h.write(R.TXF(0), tx_words(Frame(ident, bytes(data), ext=True)))

pump(1.5)
good = [r for r in rows if r['ok']]
print(f'{len(rows)} frames in 1.5 s, {len(good)} good', flush=True)
for m, r in status.items():
    print(f'motor ID {m} (0x{m:02x}): position {r["pos_deg"]} deg, speed {r["erpm"]} erpm, current {r["amps"]} A, {r["temp_c"]} C', flush=True)
if not status:
    print('no servo-mode status frames seen; ids with good CRC:', sorted({r["id"] for r in good})[:10], flush=True)
if args.move and status:
    m = max(seen, key=seen.get)
    r = status[m]
    print(f'moving motor ID {m} (seen {seen[m]} times)', flush=True)
    p0 = r['pos_deg']
    for target in (p0 + args.deg, p0 - args.deg, p0):
        print(f'-> position {target:.1f} deg (speed cap {args.erpm} erpm)', flush=True)
        rows.append(dict(host_s=round(time.time() - t0, 4), cmd_deg=target))
        send((6 << 8) | m, struct.pack('>ihh', int(target * 10000), args.erpm // 10, args.erpm // 10))
        pump(args.hold)
        print(f'   now at {status[m]["pos_deg"]} deg, {status[m]["amps"]} A', flush=True)
link.stream_on(0); h.write(R.CTRL, 0)
fields = []
for r in rows:
    fields += [k for k in r if k not in fields]
out = 'servo_log_%d.csv' % int(time.time())
with open(out, 'w', newline='') as fh:
    w = csv.DictWriter(fh, fieldnames=fields); w.writeheader(); w.writerows(rows)
print(f'{len(rows)} rows -> {out}', flush=True)
