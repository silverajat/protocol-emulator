"""One remote, two worlds, second half: the light strip's own IR remote drives the rover's wheel.

One chip, two engines at once:
  engine 0  CAN node      -> CubeMars AK motor in MIT mode, through the SN65HVD230 (J3 pins 9-10)
  engine 1  NEC IR decoder <- the LED board's own IR receiver
Every button press changes the wheel's target speed; the laptop turns it into the motor's
velocity command and sends it at --rate frames per second. Lift the wheel first.

  python sw/remote_rover.py --motor 1 --seconds 60
  python sw/remote_rover.py --motor 1 --speeds 0,1,2,3,-2      (the steps the buttons cycle through)
"""
import argparse
import csv
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from bench import program, CAN_TX, CAN_RX                     # noqa: E402
from pemu import ak                                             # noqa: E402
from pemu import config as R                                    # noqa: E402
from pemu.can import tx_words, rx_need, decode                  # noqa: E402
from pemu.config import EngineConfig                            # noqa: E402
from pemu.host import BridgeLink, Host                          # noqa: E402
from pemu.ir import nec_config, nec_word                        # noqa: E402

CLK_HZ = 27_000_000


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--port')
    ap.add_argument('--bitrate', type=int, default=1_000_000)
    ap.add_argument('--motor', type=int, default=1)
    ap.add_argument('--model', default='AK80-8', choices=sorted(ak.MODELS))
    ap.add_argument('--speeds', default='0,1,2,3,-2', help='rad/s steps the buttons cycle through')
    ap.add_argument('--kd', type=float, default=2.0)
    ap.add_argument('--rate', type=float, default=50.0)
    ap.add_argument('--seconds', type=float, default=60.0)
    ap.add_argument('--out', default='remote_rover_log.csv')
    ap.add_argument('--sim', action='store_true', help='smoke test on the golden model (no remote, no motor)')
    args = ap.parse_args()
    speeds = [float(s) for s in args.speeds.split(',')]
    lim = ak.MODELS[args.model]

    if args.sim:
        from pemu.board import ModelBoard
        link = ModelBoard()
    else:
        from pe import find_port
        link = BridgeLink(args.port or find_port())
    h = Host(link)
    can = program('can', 0)
    ir = program('ir_nec_rx', len(can))
    bit = CLK_HZ // args.bitrate
    h.write(R.CTRL, 0)
    h.load(0, EngineConfig(serial=True, monitor=True, out_base=CAN_TX, out_cnt=1, set_base=CAN_TX,
                           set_cnt=1, in_base=CAN_RX, jmp_pin=CAN_RX, resync_pin=CAN_RX, resync_edge=1,
                           bt_period=bit, bt_point=bit * 3 // 4, stuff_n=5, crc_poly=0x4599,
                           crc_width=15, out_shr=True, in_shr=True, autopull=True, autopush=True), can)
    h.load(1, nec_config(R.ui(7), CLK_HZ).for_program(ir), ir)
    h.write(R.PIN_OD, 1 << CAN_TX)
    h.write(R.EVENTS, 0)
    h.write(R.CTRL, 0x33)
    link.stream_on(0b11)
    t0 = time.time()
    rows, words = [], []

    def log(kind, **kv):
        row = dict(kind=kind, host_s=round(time.time() - t0, 4), **kv)
        rows.append(row)
        if kind != 'cmd':
            print(' '.join(f'{k}={v}' for k, v in row.items()))

    step, v = 0, speeds[0]
    print(f'motor {args.motor}: press any button on the remote to step through {speeds} rad/s '
          f'({args.seconds:.0f} s; Ctrl-C stops the wheel)')
    h.write(R.TXF(0), tx_words(ak.special(args.motor, ak.ENTER)))
    next_cmd = time.time()
    try:
        while time.time() - t0 < args.seconds:
            status = h.read(R.STATUS)
            if time.time() >= next_cmd and status & 4:              # CAN TX FIFO empty
                h.write(R.TXF(0), tx_words(ak.command(args.motor, v=v, kd=args.kd, lim=lim)))
                log('cmd', v_des=v)
                next_cmd += 1.0 / args.rate
            for e, w in link.poll_stream(0.002):
                if e == 1:
                    b = nec_word(w)
                    if b:
                        step = (step + 1) % len(speeds)
                        v = speeds[step]
                        log('button', address=f'0x{b[0]:02x}', command=f'0x{b[1]:02x}', v_des=v)
                elif e == 0:
                    words.append(w)
                    need = rx_need(words)
                    if need and len(words) == need:
                        f = decode(words)
                        words = []
                        m = ak.reply(f, lim)
                        if m and len(rows) % 25 == 0:
                            log('motor', v_rads=round(m['v'], 3), t_Nm=round(m['t'], 3))
    except KeyboardInterrupt:
        print('stopping')
    finally:
        for _ in range(3):
            h.write(R.TXF(0), tx_words(ak.command(args.motor, v=0, kd=args.kd, lim=lim)))
            time.sleep(0.02)
        h.write(R.TXF(0), tx_words(ak.special(args.motor, ak.EXIT)))
        time.sleep(0.05)
        link.stream_on(0)
        fields = []
        for r in rows:
            fields += [k for k in r if k not in fields]
        with open(args.out, 'w', newline='') as fh:
            wr = csv.DictWriter(fh, fieldnames=fields)
            wr.writeheader()
            wr.writerows(rows)
        print(f'wheel stopped, motor mode off; {len(rows)} rows -> {args.out}')


if __name__ == '__main__':
    main()
