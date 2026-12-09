"""Room lights + power meter, all from one chip at once:
  engine 0  NEC IR receiver   - the remote picks a light mode
  engine 1  WS2812 output     - drives the room strip (data on J3 pin 5 = uio2 by default)
  engine 2  I2C master        - reads the INA228 in the strip's +5 V line (current and voltage)
Every button press and every INA reading is logged with its time, so the plot shows the press
and the current jumping on one time axis. Brightness is capped (default 50/255) to keep the
strip current around 1-2 A: the + line runs through the INA228's screw terminals, never the breadboard."""
import argparse, colorsys, csv, math, os, sys, time
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from bench import program, SDA, SCL, INA_VBUS, INA_VSHUNT, CLK_HZ
from pemu import config as R
from pemu.config import EngineConfig
from pemu.host import BridgeLink, Host
from pemu.ir import nec_config, nec_word

MODES = ['rainbow', 'red', 'green', 'blue', 'white', 'chase', 'purple', 'cyan', 'breathe', 'off']
SOLID = {'red': (255, 0, 0), 'green': (0, 255, 0), 'blue': (0, 0, 255), 'white': (255, 255, 255),
         'purple': (140, 0, 255), 'cyan': (0, 200, 255)}

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument('--port')
ap.add_argument('--leds', type=int, default=115)
ap.add_argument('--pin', type=int, default=2, help='uio pin for strip data (J3 pin = this + 3)')
ap.add_argument('--bright', type=int, default=50, help='0-255 cap (current scales with it)')
ap.add_argument('--seconds', type=float, default=120)
ap.add_argument('--ina-addr', type=lambda s: int(s, 0), default=0x40)
ap.add_argument('--shunt-mohm', type=float, default=2.0)
ap.add_argument('--demo', action='store_true', help='no remote needed: step through the modes every 4 s')
ap.add_argument('--out', default='lights_power_log.csv')
args = ap.parse_args()

if args.port == 'sim':
    from pemu.board import ModelBoard
    link = ModelBoard()
else:
    from pe import find_port
    link = BridgeLink(args.port or find_port())
    time.sleep(0.2)
    link.ser.reset_input_buffer()
h = Host(link)
pin = R.uio(args.pin)
ir, ws, i2c = program('ir_nec_rx', 0), program('ws2812', 16), program('i2c_master', 24)
h.write(R.CTRL, 0)
h.load(0, nec_config(R.ui(7), CLK_HZ), ir)
h.load(1, EngineConfig(clkdiv=3, out_base=pin, out_cnt=1, set_base=pin, set_cnt=1, autopull=True,
                       pull_thresh=24).for_program(ws), ws)
h.load(2, EngineConfig(clkdiv=CLK_HZ // (4 * 100_000) - 1, serial=True, clk=True, clk_pin=SCL, duplex=True,
                       stretch=True, out_base=SDA, out_cnt=1, set_base=SCL, set_cnt=1, in_base=SDA), i2c)
h.write(R.PIN_OD, (1 << SDA) | (1 << SCL))
h.write(R.CTRL, 0x77)
if hasattr(link, 'stream_on'):
    link.stream_on(0b101)

step = lambda name, nine=0: (i2c.labels[name] << 26) | (nine << 17)
a = args.ina_addr
def ina_read(reg):
    return [step('start', (a << 2) | 1), step('byte', (reg << 1) | 1), step('start', (((a << 1) | 1) << 1) | 1),
            step('byte', 0x1FE), step('byte', 0x1FE), step('byte', 0x1FF), step('stop')]

rows, replies, reg, queue = [], [], None, []
mode, k, t0 = ('rainbow' if not args.demo else MODES[0]), 0, time.time()
vbus = amps = None
per_mode = {}
print(f'room lights from the chip: IR in (engine 0), WS2812 out on J3 pin {args.pin + 3} (engine 1), '
      f'INA228 over I2C (engine 2); {args.leds} LEDs, brightness {args.bright}/255', flush=True)
print('press buttons on the remote' if not args.demo else 'demo: a new mode every 4 s', flush=True)
next_print = t0 + 1
try:
    while time.time() - t0 < args.seconds:
        now = time.time() - t0
        if args.demo:
            new = MODES[int(now // 4) % len(MODES)]
            if new != mode:
                mode = new
                print(f'[{now:6.2f} s] mode -> {mode}', flush=True)
                rows.append(dict(t=round(now, 3), event='mode', mode=mode))
        # INA228: alternate shunt (current) and bus (voltage) reads
        if reg is None:
            reg = INA_VSHUNT if (k % 2 == 0 or vbus is None) else INA_VBUS
            queue, replies = ina_read(reg), []
        if queue and h.status(2)['tx_empty']:
            h.write(R.TXF(2), queue[:4]); queue = queue[4:]
        for e, w in (link.poll_stream(0.002) if hasattr(link, 'poll_stream') else []):
            if e == 0:
                b = nec_word(w)
                if b:
                    mode = MODES[b[1] % len(MODES)]
                    print(f'[{now:6.2f} s] button 0x{b[1]:02x} -> {mode}', flush=True)
                    rows.append(dict(t=round(now, 3), event='button', mode=mode, value=f'0x{b[1]:02x}'))
            elif e == 2:
                replies.append(w & 0x1FF)
                if len(replies) == 6:
                    ok = all(x & 1 == 0 for x in replies[:3])
                    raw = ((replies[3] >> 1) << 16) | ((replies[4] >> 1) << 8) | (replies[5] >> 1)
                    if not ok:
                        rows.append(dict(t=round(now, 3), event='ina', mode=mode, value='no ACK'))
                    elif reg == INA_VBUS:
                        vbus = (raw >> 4) * 195.3125e-6
                        rows.append(dict(t=round(now, 3), event='vbus', mode=mode, value=round(vbus, 4)))
                    else:
                        v = ((raw >> 4) ^ 0x80000) - 0x80000
                        amps = v * 312.5e-9 / (args.shunt_mohm / 1000)
                        rows.append(dict(t=round(now, 3), event='amps', mode=mode, value=round(amps, 4)))
                        per_mode.setdefault(mode, []).append(amps)
                    reg = None
        # one frame to the strip
        words = []
        for i in range(args.leds):
            if mode == 'rainbow':
                rgb = tuple(int(x * 255) for x in colorsys.hsv_to_rgb(((i * 360 / args.leds + k * 4) % 360) / 360, 1, 1))
            elif mode == 'chase':
                rgb = (255, 80, 0) if (i - k) % 12 < 3 else (0, 0, 0)
            elif mode == 'breathe':
                v = int(255 * (0.5 + 0.5 * math.sin(k / 8))); rgb = (v, v // 3, v)
            elif mode == 'off':
                rgb = (0, 0, 0)
            else:
                rgb = SOLID[mode]
            r, g, bl = (x * args.bright // 255 for x in rgb)
            words.append(g << 24 | r << 16 | bl << 8)
        h.send(1, words)
        k += 1
        if time.time() >= next_print and amps is not None:
            next_print += 1
            p = f', {amps * vbus:.2f} W' if vbus else ''
            print(f'           strip: {amps:.3f} A at {vbus or 0:.2f} V{p}  ({mode})', flush=True)
except KeyboardInterrupt:
    pass
h.send(1, [0] * args.leds)
if hasattr(link, 'stream_on'):
    link.stream_on(0)
h.write(R.CTRL, 0)
with open(args.out, 'w', newline='') as fh:
    w = csv.DictWriter(fh, fieldnames=['t', 'event', 'mode', 'value']); w.writeheader(); w.writerows(rows)
print('\naverage strip current per mode:')
for m, xs in per_mode.items():
    print(f'  {m:8s} {sum(xs) / len(xs):6.3f} A  ({len(xs)} readings)')
print(f'{len(rows)} rows -> {args.out}')
