"""Remote -> rover steering, one chip: engine 0 = CAN node (servo mode, 250 kbit/s), engine 1 = NEC IR
decoder on the board's own receiver. Each button press steps the steering angle; the motor's own
status frames are logged with the chip's timestamps."""
import argparse, csv, struct, sys, time
sys.path.insert(0, 'sw')
from pe import find_port
from bench import program, CAN_TX, CAN_RX, CLK_HZ
from pemu import config as R
from pemu.config import EngineConfig
from pemu.host import BridgeLink, Host
from pemu.can import Frame, tx_words, rx_need, decode
from pemu.ir import nec_config, nec_word

ap = argparse.ArgumentParser()
ap.add_argument('--bitrate', type=int, default=250_000)
ap.add_argument('--motor', type=int, default=116)
ap.add_argument('--steps', default='0,10,20,10', help='angles (deg, relative to the start) the buttons cycle through')
ap.add_argument('--erpm', type=int, default=4000)
ap.add_argument('--seconds', type=float, default=60)
args = ap.parse_args()
steps = [float(s) for s in args.steps.split(',')]

link = BridgeLink(find_port()); h = Host(link)
can = program('can', 0)
ir = program('ir_nec_rx', len(can))
bit = CLK_HZ // args.bitrate
h.write(R.CTRL, 0)
h.load(0, EngineConfig(serial=True, monitor=True, out_base=CAN_TX, out_cnt=1, set_base=CAN_TX, set_cnt=1,
                       in_base=CAN_RX, jmp_pin=CAN_RX, resync_pin=CAN_RX, resync_edge=1, bt_period=bit,
                       bt_point=bit * 3 // 4, stuff_n=5, crc_poly=0x4599, crc_width=15, out_shr=True,
                       in_shr=True, autopull=True, autopush=True), can)
h.load(1, nec_config(R.ui(7), CLK_HZ), ir)
h.write(R.PIN_OD, 1 << CAN_TX)
h.write(R.CTRL, 0x33)
t0c = h.read(R.TIME); t0 = time.time()
link.stream_on(0b11)
words, rows, pos = [], [], None

def log(**kv):
    rows.append(dict(host_s=round(time.time() - t0, 4), **kv))

def handle(e, w):
    global words, pos
    if e == 1:
        b = nec_word(w)
        return b
    words.append(w)
    need = rx_need(words)
    if need and len(words) >= need:
        f = decode(words[:need]); words = words[need:]
        if f.crc_ok and f.ext and f.ident == (0x29 << 8) | args.motor and len(f.data) >= 7:
            p, s, c, temp = struct.unpack('>hhhb', f.data[:7])
            pos = p / 10
            log(kind='status', chip_s=round(((f.time or 0) - t0c) % (1 << 32) / CLK_HZ, 6),
                pos_deg=pos, erpm=s * 10, amps=c / 100)
    return None

end = time.time() + 2
while time.time() < end and pos is None:
    for e, w in link.poll_stream(0.01):
        handle(e, w)
if pos is None:
    print(f'motor {args.motor} not heard on the bus: check power and CAN wires', flush=True)
else:
    p0, k = pos, 0
    print(f'motor {args.motor} at {p0} deg. Press any button on the remote (pointed at the LED board) '
          f'to step through {[p0 + s for s in steps]} deg; {args.seconds:.0f} s', flush=True)
    end = time.time() + args.seconds
    while time.time() < end:
        for e, w in link.poll_stream(0.01):
            b = handle(e, w)
            if b:
                k = (k + 1) % len(steps)
                target = p0 + steps[k]
                print(f'  button 0x{b[1]:02x} -> steering to {target:.1f} deg (now at {pos} deg)', flush=True)
                log(kind='button', address=b[0], command=b[1], cmd_deg=target)
                h.write(R.TXF(0), tx_words(Frame((6 << 8) | args.motor,
                        struct.pack('>ihh', int(target * 10000), args.erpm // 10, args.erpm // 10), ext=True)))
    print(f'done; returning to {p0} deg', flush=True)
    h.write(R.TXF(0), tx_words(Frame((6 << 8) | args.motor,
            struct.pack('>ihh', int(p0 * 10000), args.erpm // 10, args.erpm // 10), ext=True)))
    time.sleep(2)
link.stream_on(0); h.write(R.CTRL, 0)
out = 'remote_log_%d.csv' % int(time.time())
fields = []
for r in rows:
    fields += [k for k in r if k not in fields]
with open(out, 'w', newline='') as fh:
    w = csv.DictWriter(fh, fieldnames=fields); w.writeheader(); w.writerows(rows)
print(f'{len(rows)} rows -> {out}', flush=True)
