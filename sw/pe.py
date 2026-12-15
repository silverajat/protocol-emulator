#!/usr/bin/env python3
"""Laptop tool for the protocol emulator on the LED board (ESP32 USB -> FPGA playing the chip).

    python sw/pe.py id                    read the chip ID (checks the whole link)
    python sw/pe.py blink                 an engine blinks LED0 by itself
    python sw/pe.py uart "hello rover"    engine 0 sends UART, engine 1 receives it, text comes back
    python sw/pe.py can                   two engines run the CAN program as two nodes on a one-wire
                                          bus: put a jumper between J3 pins 9 and 10 (uio6, uio7)
    python sw/pe.py swd                   read an ARM microcontroller's debug ID over SWD: J3 pin 3
                                          (uio0) to SWDIO, pin 4 (uio1) to SWCLK, GND to GND
    python sw/pe.py rgb 255 80 0          the chip drives the board's RGB strip (PWM from one engine)
    python sw/pe.py ir                    print the buttons of any NEC IR remote pointed at the board
    python sw/pe.py remote                IR remote -> strip colour: every button picks a colour
    python sw/pe.py detect --pin ui7      the protocol detective: what is on this pin? (ui7 = the IR
                                          receiver: press a remote; J3 pins are uio0..uio7)
    python sw/pe.py speedrun              9 protocols on the same chip, one after another, each checked
    python sw/pe.py ws2812 --leds 30      a rainbow on a WS2812 strip: data on J3 pin 3 (uio0), 5 V and GND
    python sw/pe.py sdcard                read an SD card's maker, name, serial and size over SPI (read-only)
    python sw/pe.py lights --leds 115     IR remote -> WS2812 room strip (decode on engine 0, strip on engine 1)
    python sw/pe.py lockstep              the board against the golden model, clock for clock
    python sw/pe.py peek 0x05             read a register
    python sw/pe.py poke 0x07 0           write a register

The port is found automatically (ESP32-C3 USB, VID 303A); --port COM10 picks one by hand.
--sim runs everything on the golden model wired like the board instead (no hardware).
Needs: pip install pyserial (not for --sim)
"""

import argparse
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from pemu import assemble, EngineConfig  # noqa: E402
from pemu import config as R  # noqa: E402
from pemu.host import Host, BridgeLink  # noqa: E402

PROGS = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'programs')
CLK_HZ = 27_000_000     # the LED board runs the chip at 27 MHz


def find_port():
    from serial.tools import list_ports
    for p in list_ports.comports():
        if p.vid == 0x303A:
            return p.device
    sys.exit('no ESP32-C3 found on USB; pass --port')


def program(name, origin):
    with open(os.path.join(PROGS, name + '.pio')) as f:
        return assemble(f.read(), origin)


def cmd_id(h, args):
    v = h.read(R.ID)
    print(f'ID 0x{v:08x}', '(PEMU, link OK)' if v == R.CHIP_ID else '(wrong: check the board)')
    return v == R.CHIP_ID


def cmd_blink(h, args):
    p = assemble("""
    .wrap_target
        set pins, 1
        set x, 31
    on: jmp x--, on [7]
        set pins, 0
        set x, 31
    off: jmp x--, off [7]
    .wrap
    """, 40)
    h.write(R.CTRL, 0)
    h.load(2, EngineConfig(clkdiv=0x3FFF, set_base=R.uo(6), set_cnt=1), p)
    h.write(R.CTRL, 0x44)
    print('LED0 should now blink about once a second, run by engine 2 alone.')
    return True


def cmd_uart(h, args, baud=115200):
    text = args.text.encode()
    tx = program('uart_tx', 0)
    rx = program('uart_rx', len(tx))
    bit = round(CLK_HZ / baud)
    h.write(R.CTRL, 0)
    h.load(0, EngineConfig(serial=True, out_base=R.uo(2), out_cnt=1, set_base=R.uo(2), set_cnt=1,
                           out_shr=True, bt_period=bit, bt_point=bit // 2), tx)
    h.load(1, EngineConfig(serial=True, in_base=R.ui(3), jmp_pin=R.ui(3), in_shr=True, resync_pin=R.ui(3),
                           resync_edge=1, bt_period=bit, bt_point=bit // 2), rx)
    h.write(R.CTRL, 0x33)
    got = bytearray()
    tries = 0
    for b in text:
        h.send(0, [b])
        got += bytes(v & 0xFF for v in h.recv(1))
    while len(got) < len(text) and tries < 50:
        got += bytes(v & 0xFF for v in h.recv(1))
        tries += 1
    print(f'sent     {text!r}\nreceived {bytes(got)!r}  ({baud} baud, engine 0 -> wire -> engine 1)')
    ev = h.read(R.EVENTS)
    if ev & 1:
        print('framing error flagged (event 0)')
    return bytes(got) == text


def cmd_can(h, args, bitrate=500_000):
    from pemu.can import Frame, tx_words, rx_need, decode
    can = program('can', 0)
    bit = CLK_HZ // bitrate
    def cfg(pin):
        return EngineConfig(serial=True, monitor=True, out_base=pin, out_cnt=1, set_base=pin, set_cnt=1,
                            in_base=pin, jmp_pin=pin, resync_pin=pin, resync_edge=1, bt_period=bit,
                            bt_point=bit * 3 // 4, stuff_n=5, crc_poly=0x4599, crc_width=15,
                            out_shr=True, in_shr=True, autopull=True, autopush=True)
    h.write(R.CTRL, 0)
    h.load(0, cfg(6), can)
    h.load(1, cfg(7).for_program(can))
    h.write(R.PIN_OD, 0xC0)
    h.write(R.EVENTS, 0)
    h.write(R.CTRL, 0x33)
    time.sleep(0.05)
    f = Frame(0x0A5, args.text.encode()[:6])
    h.write(R.TXF(0), tx_words(f))     # one burst: the frame must not run dry once it starts
    for _ in range(100):
        if h.read(R.EVENTS) & 6:
            break
    ev = h.read(R.EVENTS)
    words = []
    for _ in range(100):
        words += h.recv(1)
        if words and rx_need(words) == len(words):
            break
    print(f'engine 0 sent  id 0x{f.ident:03x} data {f.data!r} at {bitrate // 1000} kbit/s: '
          + ('ACKed by engine 1' if ev & 2 else 'NOT acked (expected with a transceiver on pins 9-10: this self-test ACKs over the bare 9-10 jumper; with no jumper and no transceiver, fit one)'))
    if words and rx_need(words) == len(words):
        g = decode(words)
        print(f'engine 1 got   id 0x{g.ident:03x} data {g.data!r} crc {"ok" if g.crc_ok else "BAD"}, '
              f'start of frame at TIME {g.time}')
        return g.crc_ok and g.ident == f.ident and g.data == f.data and bool(ev & 2)
    print('engine 1 received nothing')
    return False


def cmd_canfault(h, args):
    """Inject a frame with a deliberately wrong CRC: every receiver rejects it and emits an error
    frame. A misbehaving-device demo for a bus you own (can_fault.pio)."""
    from pemu.can import Frame, tx_words
    fault = program('can_fault', 0)
    bit = CLK_HZ // args.bitrate
    cfg = EngineConfig(serial=True, monitor=True, out_base=6, out_cnt=1, set_base=6, set_cnt=1,
                       in_base=6, jmp_pin=6, resync_pin=6, resync_edge=1, bt_period=bit,
                       bt_point=bit * 3 // 4, stuff_n=5, crc_poly=0x4599, crc_width=15,
                       out_shr=True, in_shr=True, autopull=True, autopush=True)
    h.write(R.CTRL, 0)
    h.load(0, cfg.for_program(fault), fault)
    h.write(R.PIN_OD, 0x40)
    h.write(R.EVENTS, 0)
    h.write(R.CTRL, 0x1)
    f = Frame(args.id, args.text.encode()[:8])
    h.write(R.TXF(0), tx_words(f, corrupt_crc=True))   # one burst; bit 31 inverts the CRC
    for _ in range(200):
        if h.read(R.EVENTS) & 6:
            break
        time.sleep(0.005)
    ev = h.read(R.EVENTS)
    print(f'sent id 0x{f.ident:03x} with a corrupted CRC at {args.bitrate // 1000} kbit/s on J3 pin 9')
    print('a conforming receiver (PCAN) should reject it and raise an error frame; '
          + ('bus signalled an error (no ACK/bit error)' if ev & 4 else 'frame was ACKed' if ev & 2 else 'no response yet'))
    return bool(ev & 6)


def cmd_canbusoff(h, args):
    """Targeted bus-off attack (can_busoff.pio): drive dominant over one identifier's frames until
    its transmitter goes bus-off. Only on a bus you own; other identifiers are left untouched."""
    from pemu import canattack
    busoff = program('can_busoff', 0)
    h.write(R.CTRL, 0)
    h.load(0, canattack.config(CLK_HZ, args.bitrate, 6).for_program(busoff), busoff)
    h.write(R.PIN_OD, 0x40)
    h.write(R.EVENTS, 0)
    link = h.link
    link.stream_on(1)
    h.write(R.CTRL, 0x1)
    h.send(0, [canattack.target_word(args.id), args.hold])
    print(f'attacking ID 0x{args.id:03x} on J3 pin 9 at {args.bitrate // 1000} kbit/s, '
          f'dominant hold {args.hold + 1} bits')
    print('watch the victim on PCAN: error-active -> error-passive (16 hits) -> bus-off (32 hits); '
          'frames with other IDs pass untouched')
    hits, end = [], time.time() + args.seconds
    while time.time() < end:
        for e, t in link.poll_stream(0.05):
            if e == 0:
                hits.append(t)
                print(f'  hit {len(hits):2d}: dominant injected over ID 0x{args.id:03x}, start-of-frame TIME {t}')
    link.stream_on(0)
    h.write(R.CTRL, 0)
    print(f'{len(hits)} frames attacked')
    return len(hits) > 0


def cmd_ps2(h, args):
    """Read PS/2 device-to-host frames (keyboard / mouse scan codes). DATA on uio0, CLK on uio1,
    both with pull-ups. Written after the chip was frozen (no RTL change)."""
    ps2 = program('ps2', 0)
    cfg = EngineConfig(serial=True, in_base=0, in_shr=True)
    h.write(R.CTRL, 0)
    h.load(0, cfg.for_program(ps2), ps2)
    link = h.link
    link.stream_on(1)
    h.write(R.CTRL, 0x1)
    print('reading PS/2 scan codes (DATA=uio0, CLK=uio1, both pulled up); press keys...')
    n, end = 0, time.time() + args.seconds
    try:
        while time.time() < end:
            for e, w in link.poll_stream(0.1):
                if e == 0:
                    n += 1
                    print(f'  scan code 0x{w & 0xFF:02X}')
    finally:
        link.stream_on(0)
        h.write(R.CTRL, 0)
    print(f'{n} scan codes')
    return n > 0


def cmd_swd(h, args):
    import asyncio
    from pemu import swd
    p = program('swd', 0)
    h.write(R.CTRL, 0)
    h.load(0, EngineConfig(clkdiv=7, serial=True, clk=True, clk_pin=1, out_base=0, out_cnt=1,
                           set_base=0, set_cnt=2, in_base=0, out_shr=True, in_shr=True), p)
    h.write(R.CTRL, 0x11)

    async def xfer(words, nret):
        h.send(0, words)
        out = []
        for _ in range(200):
            out += h.recv(0, nret - len(out))
            if len(out) == nret:
                break
        else:
            raise SystemExit('the SWD engine did not answer (check the board link with `id`)')
        return out

    async def run():
        host = swd.Swd(p.labels, xfer)
        await host.seq(swd.JTAG_TO_SWD)
        ack, idcode = await host.read(0, swd.DP_IDCODE)
        if ack != swd.ACK_OK:
            print(f'no SWD target answered (ACK {ack:03b}); check SWDIO/SWCLK/GND and target power')
            return False
        known = {0x2BA01477: 'Cortex-M3/M4 SW-DP (STM32F1/F3/F4/L4...)',
                 0x5BA02477: 'Cortex-M7 SW-DP (STM32F7/H7)',
                 0x0BC11477: 'Cortex-M0/M0+ SW-DP (STM32F0/G0/L0/C0)',
                 0x0BC12477: 'Cortex-M0+ SW-DP v2 (RP2040)',
                 0x0BE12477: 'Cortex-M33 SW-DP (STM32L5/U5/H5)'}
        print(f'DP IDCODE 0x{idcode:08x}  {known.get(idcode, "(an ARM debug port)")}')
        await host.write(0, swd.DP_CTRLSTAT, 0x50000000)
        ack, stat = await host.read(0, swd.DP_CTRLSTAT)
        up = stat is not None and stat >> 29 & 5 == 5
        print(f'debug power-up {"acknowledged" if up else "NOT acknowledged"} (CTRL/STAT 0x{stat or 0:08x})')
        return up
    return asyncio.run(run())


RGB_ORIGIN = 40      # rgb_pwm after ir_nec_rx (14 words) leaves room; both fit with spare


def _rgb_start(h):
    p = program('rgb_pwm', RGB_ORIGIN)
    h.load(1, EngineConfig(clkdiv=104, out_base=R.uo(2), out_cnt=3, out_shr=True).for_program(p), p)
    return p


def _rgb_set(h, r, g, b):
    from pemu.rgb import word
    # the board's strip MOSFETs are on uo_out[4:2] inverted (outputs reset high = strip off),
    # so send the complement: low for level/255 of the time
    h.send(1, [word(255 - r, 255 - g, 255 - b)])


def _ir_start(h):
    from pemu.ir import nec_config
    p = program('ir_nec_rx', 0)
    h.load(0, nec_config(R.ui(7), CLK_HZ), p)
    return p


def cmd_rgb(h, args):
    h.write(R.CTRL, 0)
    _rgb_start(h)
    h.write(R.CTRL, 0x22)
    _rgb_set(h, args.r, args.g, args.b)
    print(f'strip set to R {args.r} G {args.g} B {args.b} (engine 1, 255-step PWM at about 1 kHz)')
    return True


def _buttons(h, seconds):
    from pemu.ir import nec_word
    end = time.time() + seconds
    while time.time() < end:
        for w in h.recv(0):
            b = nec_word(w)
            if b:
                yield b
            else:
                print(f'  (a word that failed the NEC checks: 0x{w:08x})')
        time.sleep(0.02)


def cmd_ir(h, args):
    h.write(R.CTRL, 0)
    _ir_start(h)
    h.write(R.CTRL, 0x11)
    print(f'point a NEC IR remote at the board and press buttons ({args.seconds} s)...')
    n = 0
    for addr, cmd in _buttons(h, args.seconds):
        n += 1
        print(f'  button: address 0x{addr:02x}, command 0x{cmd:02x}')
    print(f'{n} button presses decoded by engine 0')
    return n > 0


PALETTE = [(255, 0, 0), (0, 255, 0), (0, 0, 255), (255, 160, 0), (255, 0, 160), (0, 200, 255),
           (255, 255, 255), (120, 0, 255), (40, 40, 40), (0, 0, 0)]


def cmd_remote(h, args):
    h.write(R.CTRL, 0)
    _ir_start(h)
    _rgb_start(h)
    h.write(R.CTRL, 0x33)
    _rgb_set(h, 0, 0, 0)
    print(f'IR remote -> RGB strip ({args.seconds} s): engine 0 decodes the remote, engine 1 runs the PWM.')
    for addr, cmd in _buttons(h, args.seconds):
        c = PALETTE[cmd % len(PALETTE)]
        _rgb_set(h, *c)
        print(f'  button 0x{cmd:02x} (address 0x{addr:02x}) -> R {c[0]} G {c[1]} B {c[2]}')
    _rgb_set(h, 0, 0, 0)
    return True


def cmd_detect(h, args):
    from pemu.detect import classify, from_times
    from pemu.sim import pin
    p = program('edge_capture', 0)
    h.write(R.CTRL, 0)
    h.load(0, EngineConfig(in_base=pin(args.pin, output=False)), p)
    link = h.link
    link.stream_on(1)
    h.write(R.CTRL, 0x11)
    print(f'listening on {args.pin} for up to {args.seconds} s (or {args.edges} edges)...')
    times, end = [], time.time() + args.seconds
    while time.time() < end and len(times) < args.edges:
        times += [w for e, w in link.poll_stream(0.02) if e == 0]
    link.stream_on(0)
    h.write(R.CTRL, 0)
    kind, details, sentence = classify(from_times(times), CLK_HZ)
    print(f'{len(times)} edges: {sentence}')
    if details:
        print('  ' + ', '.join(f'{k} {v}' for k, v in details.items()))
    return kind != 'unknown'


def _wait_words(h, e, n, tries=200):
    out = []
    for _ in range(tries):
        out += h.recv(e, n - len(out))
        if len(out) >= n:
            break
    return out


def _sr_manchester(h):
    tx, rx = program('manchester_tx', 0), program('manchester_rx', 20)
    h.load(0, EngineConfig(clkdiv=3, out_base=R.uo(2), out_cnt=1, set_base=R.uo(2), set_cnt=1, out_shr=True), tx)
    h.load(1, EngineConfig(clkdiv=3, in_base=R.ui(3), jmp_pin=R.ui(3), in_shr=True), rx)
    h.write(R.CTRL, 0x33)
    msg = [0xA5, 0x00, 0xFF, 0x3C]
    h.send(0, msg)
    got = [w & 0xFF for w in _wait_words(h, 1, len(msg))]
    return got == msg, f'{len(msg)} bytes, clock recovered from the data ({CLK_HZ // 64 // 1000} kbit/s)'


def _sr_spi(h):
    p = program('spi_master', 0)
    h.load(2, EngineConfig(clkdiv=1, serial=True, clk=True, clk_pin=R.uo(2), duplex=True, set_base=R.uo(2),
                           set_cnt=3, out_base=R.uo(4), out_cnt=1, in_base=R.ui(5)), p)
    h.write(R.CTRL, 0x44)
    h.send(2, [0xA5C3F0 << 8])
    got = _wait_words(h, 2, 1)
    v = got[0] & 0xFFFFFF if got else None
    return v == 0xA5C3F0, f'24 bits full duplex, MOSI looped to MISO: 0x{v or 0:06x}'


def _sr_dmx(h):
    tx, rx = program('dmx_tx', 0), program('uart_rx', 20)
    bit = CLK_HZ // 250_000
    h.load(0, EngineConfig(serial=True, out_base=R.uo(2), out_cnt=1, set_base=R.uo(2), set_cnt=1,
                           out_shr=True, bt_period=bit, bt_point=bit // 2), tx)
    h.load(1, EngineConfig(serial=True, in_base=R.ui(3), jmp_pin=R.ui(3), in_shr=True, resync_pin=R.ui(3),
                           resync_edge=1, bt_period=bit, bt_point=bit // 2), rx)
    h.write(R.CTRL, 0x33)
    chans = [0, 10, 20, 30]
    h.send(0, [(c << 1) | (i == 0) for i, c in enumerate(chans)])
    got = [w & 0xFF for w in _wait_words(h, 1, len(chans) + 1)]
    return got[-len(chans):] == chans, f'break + start code + 3 channels, read back by a UART engine: {got}'


def _sr_crc(h):
    import zlib
    p = program('crc32', 0)
    h.load(0, EngineConfig(out_shr=True, autopull=True, pull_thresh=0, crc_poly=0x04C11DB7, crc_width=32), p)
    h.write(R.CTRL, 0x11)
    msg = b'123456789'
    data = msg + bytes(-len(msg) % 4)
    h.send(0, [8 * len(msg) - 1] + [int.from_bytes(data[i:i + 4], 'little') for i in range(0, len(data), 4)])
    got = _wait_words(h, 0, 1)
    return bool(got) and got[0] == zlib.crc32(msg), f'CRC-32 of "123456789" = 0x{got[0] if got else 0:08x}'


def _sr_servo_detect(h):
    from pemu.servo import word
    from pemu.detect import classify, from_times
    src, cap = program('servo', 0), program('edge_capture', 20)
    h.load(0, EngineConfig(clkdiv=CLK_HZ // 1_000_000 - 1, set_base=R.uo(2), set_cnt=1, out_shr=True), src)
    h.load(1, EngineConfig(in_base=R.ui(3)), cap)
    h.write(R.CTRL, 0x33)
    h.send(0, [word(1500, 20000)])
    times = _wait_words(h, 1, 26, tries=2000)
    # skip the first edges: the pin starts high from reset and the first period runs on an empty FIFO
    kind, d, sentence = classify(from_times(times[6:]), CLK_HZ)
    return kind == 'PWM', f'servo pulses, identified by the edge recorder: {sentence}'


def _sr_autobaud(h):
    tx, rx = program('uart_tx', 0), program('uart_autobaud', 8)
    bit = CLK_HZ // 460_800                   # a rate engine 1 is never told
    h.load(0, EngineConfig(serial=True, out_base=R.uo(2), out_cnt=1, set_base=R.uo(2), set_cnt=1,
                           out_shr=True, bt_period=bit, bt_point=bit // 2), tx)
    h.load(1, EngineConfig(serial=True, in_base=R.ui(3), jmp_pin=R.ui(3), in_shr=True, out_shr=True,
                           resync_pin=R.ui(3), resync_edge=1), rx)
    h.write(R.CTRL, 0x11)                     # the sender alone first: an earlier step may have left
    h.send(0, [0xFF])                         # the line low, so idle it with 0xFF before engine 1 listens
    for _ in range(5):
        h.read(R.STATUS)
    h.write(R.CTRL, 0x23)                     # now start engine 1 (restart it, keep engine 0 running)
    h.send(0, [ord('U')])                     # the 'U' it measures the rate from
    for _ in range(20):                       # let the line idle after the 'U' (host reads take time,
        h.read(R.STATUS)                      # on the board and in the simulation alike)
    msg = b'hi'
    h.send(0, list(msg))
    got = bytes(w & 0xFF for w in _wait_words(h, 1, len(msg)))
    return got == msg, f'engine 1 measured the rate itself ({CLK_HZ // bit // 1000} kbaud) and read {got!r}'


def _sr_rgb(h):
    _rgb_start(h)
    h.write(R.CTRL, 0x22)
    for c in [(255, 0, 0), (0, 255, 0), (0, 0, 255), (255, 255, 255), (0, 0, 0)]:
        _rgb_set(h, *c)
        time.sleep(0.25)
    return True, 'RGB strip: red, green, blue, white (look at the strip)'


def cmd_speedrun(h, args):
    import argparse as _ap
    import contextlib
    import io
    steps = [
        ('UART', lambda: cmd_uart(h, _ap.Namespace(text='speedrun')), 'engine 0 -> wire -> engine 1, 115200 baud'),
        ('CAN', lambda: cmd_can(h, _ap.Namespace(text='rover!')), 'two engines as two nodes, ACKed (needs the J3 pins 9-10 jumper)'),
        ('Manchester', lambda: _sr_manchester(h), None),
        ('SPI', lambda: _sr_spi(h), None),
        ('DMX512', lambda: _sr_dmx(h), None),
        ('CRC-32', lambda: _sr_crc(h), None),
        ('Servo + detective', lambda: _sr_servo_detect(h), None),
        ('Auto-baud UART', lambda: _sr_autobaud(h), None),
        ('RGB PWM', lambda: _sr_rgb(h), None),
    ]
    print('Protocol speedrun: one chip, the same pins, a new program each time\n')
    passed = 0
    t_all = time.time()
    for i, (name, fn, note) in enumerate(steps, 1):
        h.write(R.CTRL, 0)
        h.write(R.EVENTS, 0)
        t0 = time.time()
        buf = io.StringIO()
        try:
            with contextlib.redirect_stdout(buf):
                r = fn()
        except Exception as e:                     # keep going: show what failed
            r = (False, f'error: {e}')
        ok, detail = r if isinstance(r, tuple) else (bool(r), note)
        passed += ok
        print(f'  {"OK  " if ok else "FAIL"} {i}. {name:18s} {detail}  ({time.time() - t0:.2f} s)')
    h.write(R.CTRL, 0)
    print(f'\n{passed}/{len(steps)} protocols in {time.time() - t_all:.1f} s, no hardware changed')
    return passed == len(steps)


def cmd_lockstep(h, args):
    from pemu import lockstep
    from pemu.board import ModelBoard
    print('running the same three programs on the board and on the golden model...')
    board = lockstep.run_sync(h, h.link, args.changes, CLK_HZ)
    m = ModelBoard()
    model = lockstep.run_sync(Host(m), m, args.changes, CLK_HZ)
    n, diff = lockstep.compare(board, model)
    span = board[-1][0] if board else 0
    if diff is None and board:
        print(f'{n} pin changes over {span:,} clocks: identical, every change on the same clock')
        return True
    i, a, b = diff if diff else (0, None, None)
    print(f'{n} changes matched, then a difference at change {i}: board {a}, model {b}')
    return False


def cmd_ws2812(h, args):
    import colorsys
    p = program('ws2812', 0)
    pin = R.uio(args.pin)
    h.write(R.CTRL, 0)
    # at 27 MHz, CLKDIV 3: 148 ns ticks, so a 0 is 0.44 us high, a 1 0.89 us, 1.48 us per bit (in spec)
    p_cfg = EngineConfig(clkdiv=3, out_base=pin, out_cnt=1, set_base=pin, set_cnt=1, autopull=True, pull_thresh=24)
    h.load(0, p_cfg, p)
    h.write(R.CTRL, 0x11)
    print(f'rainbow on {args.leds} LEDs for {args.seconds} s (uio{args.pin} = J3 pin {args.pin + 3})')
    end, k = time.time() + args.seconds, 0
    while time.time() < end:
        words = []
        for i in range(args.leds):
            r, g, b = (int(c * args.bright) for c in colorsys.hsv_to_rgb(((i * 7 + k) % 360) / 360, 1, 1))
            words.append(g << 24 | r << 16 | b << 8)
        h.send(0, words)
        time.sleep(0.03)                 # > 50 us low between frames latches the strip
        k += 6
    h.send(0, [0] * args.leds)
    return True


LIGHT_MODES = ['rainbow', 'red', 'green', 'blue', 'warm white', 'chase', 'purple', 'cyan', 'breathe', 'off']


def cmd_lights(h, args):
    """IR remote -> WS2812 room strip: engine 0 decodes the remote, engine 1 drives the strip."""
    import colorsys, math
    from pemu.ir import nec_word
    pin = R.uio(args.pin)
    h.write(R.CTRL, 0)
    _ir_start(h)
    p = program('ws2812', 40)
    h.load(1, EngineConfig(clkdiv=3, out_base=pin, out_cnt=1, set_base=pin, set_cnt=1, autopull=True,
                           pull_thresh=24).for_program(p), p)
    h.write(R.CTRL, 0x33)
    n, mode, k = args.leds, 'rainbow', 0
    solid = {'red': (255, 0, 0), 'green': (0, 255, 0), 'blue': (0, 0, 255), 'warm white': (255, 140, 40),
             'purple': (140, 0, 255), 'cyan': (0, 200, 255)}
    print(f'IR remote -> {n}-LED WS2812 strip on uio{args.pin} (J3 pin {args.pin + 3}) for {args.seconds:.0f} s')
    print('engine 0 decodes the remote (NEC), engine 1 speaks WS2812; press any button', flush=True)
    end = time.time() + args.seconds
    while time.time() < end:
        for w in h.recv(0):
            b = nec_word(w)
            if b:
                addr, cmd = b
                mode = LIGHT_MODES[cmd % len(LIGHT_MODES)]
                print(f'  button 0x{cmd:02x} (address 0x{addr:02x}) -> {mode}', flush=True)
        words = []
        for i in range(n):
            if mode == 'rainbow':
                c = colorsys.hsv_to_rgb(((i * 360 / n + k * 4) % 360) / 360, 1, 1)
                rgb = tuple(int(x * 255) for x in c)
            elif mode == 'chase':
                rgb = (255, 80, 0) if (i - k) % 12 < 3 else (0, 0, 0)
            elif mode == 'breathe':
                v = int(255 * (0.5 + 0.5 * math.sin(k / 8)))
                rgb = (v, v // 3, v)
            elif mode == 'off':
                rgb = (0, 0, 0)
            else:
                rgb = solid[mode]
            r, g, bl = (x * args.bright // 255 for x in rgb)
            words.append(g << 24 | r << 16 | bl << 8)
        h.send(1, words)
        time.sleep(0.03)
        k += 1
    h.send(1, [0] * n)
    return True


SD_MAKERS = {0x01: 'Panasonic', 0x02: 'Toshiba/Kioxia', 0x03: 'SanDisk', 0x1B: 'Samsung', 0x1D: 'ADATA',
             0x27: 'Phison', 0x28: 'Lexar', 0x31: 'Silicon Power', 0x41: 'Kingston', 0x74: 'Transcend',
             0x82: 'Sony', 0x9F: 'Kingston (budget)'}


def cmd_sdcard(h, args):
    """Read an SD card's identity over SPI: wake-up, CMD0/8/ACMD41/58, then the CID and CSD registers.
    Read-only: no block is ever read or written."""
    sck, cs, mosi, miso = R.uio(2), R.uio(3), R.uio(4), R.uio(5)
    p = program('spi_byte', 0)
    h.write(R.CTRL, 0)
    h.load(0, EngineConfig(clkdiv=max(1, CLK_HZ // (4 * args.khz * 1000) - 1), serial=True, clk=True, clk_pin=sck,
                           duplex=True, set_base=sck, set_cnt=3, out_base=mosi, out_cnt=1, in_base=miso,
                           pull_thresh=9).for_program(p), p)
    h.write(R.CTRL, 0x11)

    def xfer(data, sel=True):
        out = []
        words = [((0 if sel else 1) << 31) | (b << 23) for b in data]
        while words:
            chunk, words = words[:4], words[4:]
            h.send(0, chunk)
            got, tries = [], 0
            while len(got) < len(chunk) and tries < 200:
                got += h.recv(0); tries += 1
            out += [w & 0xFF for w in got]
        return out

    def cmd(n, arg=0, crc=0x01, extra=0):
        xfer([0xFF], sel=False)                       # one idle byte between commands
        frame = [0x40 | n, arg >> 24 & 255, arg >> 16 & 255, arg >> 8 & 255, arg & 255, crc]
        xfer(frame)
        r1 = 0xFF
        for _ in range(10):                            # R1 arrives within 8 bytes
            r1 = xfer([0xFF])[0]
            if r1 != 0xFF:
                break
        rest = xfer([0xFF] * extra) if extra else []
        return r1, rest

    def read_block_reg(n):                             # CMD9/CMD10: R1, then a data token 0xFE and 16 bytes
        r1, _ = cmd(n)
        if r1 != 0:
            return r1, None
        for _ in range(200):
            if xfer([0xFF])[0] == 0xFE:
                data = xfer([0xFF] * 18)[:16]
                return r1, data
        return r1, None

    print(f'SD card over SPI at {args.khz} kHz: J3 pin 5 CLK, 6 CS, 7 MOSI (card CMD), 8 MISO (card DAT0)')
    if args.loop:                                      # wiring check: J3 pin 7 jumpered to pin 8, no card
        sent = [0x55, 0xA5, 0x3C, 0x00, 0xFF, 0x81]
        got = xfer(sent)
        print(f'  sent {bytes(sent).hex(" ")}\n  got  {bytes(got).hex(" ")}',
              '-> pins 7 and 8 work' if got == sent else '-> MISMATCH: check J3 pins 7/8 (solder joints, jumper)')
        return got == sent
    xfer([0xFF] * 10, sel=False)                       # >= 74 clocks with CS high: SPI-mode wake-up
    for attempt in range(8):                           # some cards need CMD0 a few times
        r1, _ = cmd(0, 0, 0x95)
        if r1 == 0x01:
            break
        xfer([0xFF] * 4, sel=False)
    print(f'  CMD0  (go idle)          R1 = 0x{r1:02x}', '(idle: card answered)' if r1 == 0x01 else '(expected 0x01)')
    if r1 != 0x01:
        print('no card answering: check the wiring, 3.3 V, and a 10k pull-up on MISO')
        return False
    r1, r7 = cmd(8, 0x1AA, 0x87, extra=4)
    v2 = r1 == 0x01 and r7[-2:] == [0x01, 0xAA]
    print(f'  CMD8  (voltage check)    R1 = 0x{r1:02x}, echo {bytes(r7).hex()}', '(SD v2 or later)' if v2 else '')
    t0 = time.time()
    while True:
        cmd(55)
        r1, _ = cmd(41, 0x40000000 if v2 else 0)
        if r1 == 0x00 or time.time() - t0 > 6:
            break
    print(f'  ACMD41 (start up)        R1 = 0x{r1:02x} after {time.time() - t0:.2f} s', '(ready)' if r1 == 0 else '(timed out)')
    if r1 != 0:
        return False
    r1, ocr = cmd(58, extra=4)
    hc = bool(ocr and ocr[0] & 0x40)
    print(f'  CMD58 (OCR)              {bytes(ocr).hex()}', '(high capacity: SDHC/SDXC)' if hc else '(standard capacity)')
    r1, cid = read_block_reg(10)
    r1b, csd = read_block_reg(9)
    xfer([0xFF] * 2, sel=False)
    if not cid:
        print('  CMD10 (CID): no data token')
        return False
    name = bytes(cid[3:8]).decode('ascii', 'replace')
    oem = bytes(cid[1:3]).decode('ascii', 'replace')
    year, month = 2000 + ((cid[13] & 0x0F) << 4 | cid[14] >> 4), cid[14] & 0x0F
    serial = int.from_bytes(bytes(cid[9:13]), 'big')
    print(f'  CMD10 (CID)              {bytes(cid).hex()}')
    size = ''
    if csd:
        print(f'  CMD9  (CSD)              {bytes(csd).hex()}')
        if csd[0] >> 6 == 1:                           # CSD version 2: capacity = (C_SIZE + 1) * 512 KiB
            c_size = (csd[7] & 0x3F) << 16 | csd[8] << 8 | csd[9]
            size = f'{(c_size + 1) * 512 * 1024 / 1e9:.1f} GB'
    print()
    print(f'  maker   0x{cid[0]:02x} {SD_MAKERS.get(cid[0], "(unknown)")}, OEM "{oem}"')
    print(f'  product "{name}", revision {cid[8] >> 4}.{cid[8] & 15}, serial {serial:08x}')
    print(f'  made    {year}-{month:02d}' + (f', capacity {size}' if size else ''))
    return True


def cmd_mic(h, args):
    """The LED board's I2S microphone, read by the chip (one engine, programs/i2s_mic.pio):
    a live sound meter. Talk, clap or play music near the board."""
    from pemu import mic
    link = h.link
    p = program('i2s_mic', 0)
    h.write(R.CTRL, 0)
    h.load(0, mic.config(CLK_HZ).for_program(p), p)
    if hasattr(link, 'stream_on'):
        link.stream_on(1)
    h.write(R.CTRL, 0x11)
    print(f'I2S microphone on the protocol emulator: SCK {mic.F_SCK / 1e6:.2f} MHz, '
          f'{mic.frame_rate(CLK_HZ):.0f} samples/s, 24-bit')
    log = open(args.log, 'w') if args.log else None
    if log:
        log.write('t_s,level_dbfs,samples\n')
    t0 = time.time()
    floor, buf, nxt, claps = None, [], t0 + 0.1, 0
    try:
        while time.time() - t0 < args.seconds:
            buf += [mic.sample(w) for e, w in link.poll_stream(0.02) if e == 0]
            if time.time() < nxt:
                continue
            nxt += 0.1
            lv = mic.dbfs(buf)
            n, buf = len(buf), []
            floor = lv if floor is None else min(floor + 0.3, lv) if lv < floor + 6 else floor + 0.05
            bar = '#' * max(0, min(50, int((lv + 90) * 50 / 80)))
            tag = ''
            if n and lv > floor + 18:
                tag = '  <-- CLAP!' if lv > -30 else '  <-- loud'
                claps += lv > -30
            print(f'{time.time() - t0:5.1f} s {lv:6.1f} dB |{bar:<50}|{tag}')
            if log:
                log.write(f'{time.time() - t0:.2f},{lv:.1f},{n}\n')
    finally:
        if hasattr(link, 'stream_on'):
            link.stream_on(0)
        h.write(R.CTRL, 0)
        if log:
            log.close()
    return True


def cmd_usbkbd(h, args):
    """The chip as a low-speed USB keyboard: it enumerates on a laptop or phone and types.
    Wiring: cut USB cable, D- (white) to J3 pin 3, D+ (green) to J3 pin 4, ground to GND,
    1.5 kOhm from D- to J3 pin 8 (the chip switches it on: soft attach), 2k from D+ to GND,
    the red 5 V wire left unconnected. The cable can stay plugged in."""
    from pemu import usb
    link = h.link
    kb = usb.Keyboard(h, CLK_HZ, log=print)
    kb.start()
    if hasattr(link, 'stream_on'):
        link.stream_on(1)
    print('USB keyboard on the protocol emulator: D- J3 pin 3, D+ J3 pin 4, pull-up J3 pin 8')
    print('attached: the chip has switched on its D- pull-up, the host should find it now')
    t_end, typed_at, said = time.time() + args.seconds, None, False
    try:
        while time.time() < t_end:
            kb.feed([w for e, w in link.poll_stream(0.002) if e == 0])
            kb.service()
            if kb.hid_ready and typed_at is None:
                typed_at = time.time() + args.wait
                print(f'enumerated as "Protocol Emulator chip": typing in {args.wait:.0f} s '
                      '(put the cursor in a text box)')
                if args.notepad and os.name == 'nt':
                    import subprocess
                    subprocess.Popen(['notepad.exe'])        # gets the focus: the chip types into it
            if typed_at and time.time() > typed_at and not said:
                kb.type(args.text)
                print(f'typing: {args.text}')
                said = True
            if said and not kb.reports and not kb.loaded and not kb.ctrl and said is True:
                print('done typing')
                said = 'done'
    finally:
        if hasattr(link, 'stream_on'):
            link.stream_on(0)
        h.write(R.CTRL, 0)
        if hasattr(link, 'reset_chip'):
            link.reset_chip()                           # pins back to inputs: detaches from USB
        print('detached')
    return bool(said)


def cmd_peek(h, args):
    print(f'0x{h.read(int(args.addr, 0)):08x}')
    return True


def cmd_poke(h, args):
    h.write(int(args.addr, 0), int(args.value, 0))
    return True


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--port')
    ap.add_argument('--sim', action='store_true', help='use the golden model instead of the board')
    sub = ap.add_subparsers(dest='cmd', required=True)
    sub.add_parser('id')
    sub.add_parser('blink')
    u = sub.add_parser('uart')
    u.add_argument('text', nargs='?', default='hello rover')
    c = sub.add_parser('can')
    c.add_argument('text', nargs='?', default='rover!')
    hexid = lambda s: int(s, 0)
    p = sub.add_parser('canfault')
    p.add_argument('text', nargs='?', default='bad!')
    p.add_argument('--id', type=hexid, default=0x0A5)
    p.add_argument('--bitrate', type=int, default=250_000)
    p = sub.add_parser('canbusoff')
    p.add_argument('--id', type=hexid, default=0x123, help='target identifier to force bus-off')
    p.add_argument('--hold', type=int, default=5, help='dominant bits driven = hold + 1')
    p.add_argument('--bitrate', type=int, default=250_000)
    p.add_argument('--seconds', type=float, default=20)
    p = sub.add_parser('ps2')
    p.add_argument('--seconds', type=float, default=30)
    sub.add_parser('swd')
    p = sub.add_parser('detect')
    p.add_argument('--pin', default='ui7')
    p.add_argument('--seconds', type=float, default=10)
    p.add_argument('--edges', type=int, default=2000)
    sub.add_parser('speedrun')
    p = sub.add_parser('ws2812')
    p.add_argument('--leds', type=int, default=30)
    p.add_argument('--pin', type=int, default=0, help='uio pin (J3 pin = this + 3)')
    p.add_argument('--seconds', type=float, default=20)
    p.add_argument('--bright', type=int, default=60)
    p = sub.add_parser('lockstep')
    p.add_argument('--changes', type=int, default=60)
    p = sub.add_parser('rgb')
    for c in 'rgb':
        p.add_argument(c, type=int)
    p = sub.add_parser('sdcard')
    p.add_argument('--khz', type=int, default=400)
    p.add_argument('--loop', action='store_true', help='wiring check with J3 pin 7 jumpered to pin 8')
    p = sub.add_parser('mic')
    p.add_argument('--seconds', type=float, default=30)
    p.add_argument('--log', default='', help='CSV of the levels')
    p = sub.add_parser('usbkbd')
    p.add_argument('text', nargs='?', default='hello from my chip!')
    p.add_argument('--seconds', type=float, default=90)
    p.add_argument('--wait', type=float, default=4, help='seconds between enumeration and typing')
    p.add_argument('--notepad', action='store_true', help='open Notepad once enumerated (Windows)')
    p = sub.add_parser('lights')
    p.add_argument('--leds', type=int, default=115)
    p.add_argument('--pin', type=int, default=0, help='uio pin (J3 pin = this + 3)')
    p.add_argument('--seconds', type=float, default=120)
    p.add_argument('--bright', type=int, default=80)
    for name in ('ir', 'remote'):
        p = sub.add_parser(name)
        p.add_argument('--seconds', type=float, default=60)
    p = sub.add_parser('peek')
    p.add_argument('addr')
    p = sub.add_parser('poke')
    p.add_argument('addr')
    p.add_argument('value')
    args = ap.parse_args()
    if args.sim:
        from pemu.board import ModelBoard
        link = ModelBoard()
    else:
        link = BridgeLink(args.port or find_port())
        time.sleep(0.2)
        link.ser.reset_input_buffer()
    h = Host(link)
    ok = globals()['cmd_' + args.cmd](h, args)
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
