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

MODES = ['cycle', 'red', 'green', 'blue', 'white', 'orange', 'purple', 'cyan', 'breathe', 'off']
SOLID = {'red': (255, 0, 0), 'green': (0, 255, 0), 'blue': (0, 0, 255), 'white': (255, 255, 255), 'orange': (255, 90, 0),
         'purple': (140, 0, 255), 'cyan': (0, 200, 255)}

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument('--port')
ap.add_argument('--leds', type=int, default=115)
ap.add_argument('--pin', type=int, default=2, help='uio pin for strip data (J3 pin = this + 3)')
ap.add_argument('--bright', type=int, default=50, help='0-255 cap (current scales with it)')
ap.add_argument('--seconds', type=float, default=120)
ap.add_argument('--ina-addr', type=lambda s: int(s, 0), default=0x40)
ap.add_argument('--shunt-mohm', type=float, default=2.0)
ap.add_argument('--diag', action='store_true', help='print INA228 registers at start')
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
ir, ws, i2c = program('ir_nec_rx', 0), program('ws2812_fill', 16), program('i2c_master', 32)
h.write(R.CTRL, 0)
h.load(0, nec_config(R.ui(7), CLK_HZ), ir)
# ws2812_fill: the host sends (LEDs - 1, colour) and the engine fills the whole strip itself, gap-free
h.load(1, EngineConfig(clkdiv=3, out_base=pin, out_cnt=1, set_base=pin, set_cnt=1, autopull=False,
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
mode, k, t0 = MODES[0], 0, time.time()
nreads, last_colour, last_fill = 0, None, 0.0
vbus = amps = None
per_mode = {}
def ina_once(reg):
    replies = []
    q = ina_read(reg)
    while q:
        if h.status(2)['tx_empty']:
            h.write(R.TXF(2), q[:4]); q = q[4:]
    end = time.time() + 1
    while len(replies) < 6 and time.time() < end:
        for e, w in (link.poll_stream(0.01) if hasattr(link, 'poll_stream') else []):
            if e == 2:
                replies.append(w & 0x1FF)
    if len(replies) < 6:
        return None
    return ((replies[3] >> 1) << 16) | ((replies[4] >> 1) << 8) | (replies[5] >> 1), replies[:3]

for name, rg in (('manufacturer ID (expect 0x5449 "TI")', 0x3E), ('device ID (expect 0x228x)', 0x3F)):
    got = ina_once(rg)
    print(f'INA228 {name}: ' + (f'0x{got[0] >> 8:04x}, ACK bits {[x & 1 for x in got[1]]}' if got else 'no reply'), flush=True)
if args.diag:
    for name, rg in (('CONFIG', 0x00), ('ADC_CONFIG', 0x01), ('SHUNT_CAL', 0x02), ('VSHUNT', 0x04), ('VBUS', 0x05),
                     ('DIETEMP', 0x06), ('DIAG_ALRT', 0x0B)):
        got = ina_once(rg)
        print(f'  reg 0x{rg:02x} {name:10s}: 3 bytes 0x{got[0]:06x}' if got else f'  reg 0x{rg:02x}: no reply', flush=True)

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
            reg = INA_VBUS if nreads % 2 else INA_VSHUNT
            nreads += 1
            # push the whole read at once: a pause in the middle of an I2C transaction longer than
            # the INA228's bus timeout (about 30 ms) resets its interface and the bytes come back 0xFF
            queue, replies = ina_read(reg), []
            while queue:
                if h.status(2)['tx_empty']:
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
        # the strip: one colour for every LED, filled by engine 1 itself
        if mode == 'cycle':
            rgb = tuple(int(x * 255) for x in colorsys.hsv_to_rgb((now * 0.1) % 1, 1, 1))
        elif mode == 'breathe':
            v = int(255 * (0.5 + 0.5 * math.sin(now * 3))); rgb = (v, v // 3, v)
        elif mode == 'off':
            rgb = (0, 0, 0)
        else:
            rgb = SOLID[mode]
        r, g, bl = (x * args.bright // 255 for x in rgb)
        colour = g << 24 | r << 16 | bl << 8
        if (colour != last_colour or time.time() - last_fill > 0.5) and h.status(1)['tx_empty']:
            h.write(R.TXF(1), [args.leds - 1, colour])
            last_colour, last_fill = colour, time.time()
        k += 1
        if time.time() >= next_print and amps is not None:
            next_print += 1
            v = f' at {vbus:.2f} V, {amps * vbus:.2f} W' if vbus and vbus > 1 else ''   # VBUS pin may be unwired
            print(f'           strip: {amps:.3f} A{v}  ({mode})', flush=True)
except KeyboardInterrupt:
    pass
time.sleep(0.01)
h.write(R.TXF(1), [args.leds - 1, 0])
time.sleep(0.02)
if hasattr(link, 'stream_on'):
    link.stream_on(0)
h.write(R.CTRL, 0)
with open(args.out, 'w', newline='') as fh:
    w = csv.DictWriter(fh, fieldnames=['t', 'event', 'mode', 'value']); w.writeheader(); w.writerows(rows)
print('\naverage strip current per mode:')
for m, xs in per_mode.items():
    print(f'  {m:8s} {sum(xs) / len(xs):6.3f} A  ({len(xs)} readings)')
print(f'{len(rows)} rows -> {args.out}')
