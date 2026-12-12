"""Targeted CAN bus-off attack (programs/can_busoff.pio): host-side helpers.

Security testing on a bus you own: the chip forces one chosen identifier's transmitter into
bus-off by overwriting its recessive bits, while every other identifier passes untouched.
"""

from .can import bits_of
from .config import EngineConfig


def target_word(ident):
    """The target's SOF + 11-bit identifier as can_busoff.pio receives them (IN_SHR, 12 bits)."""
    bits = [0] + bits_of(ident, 11)
    return sum(b << (20 + i) for i, b in enumerate(bits))


def config(clk_hz, bitrate, pin, sample=0.75):
    """A CAN node on one open-drain pin in monitor mode, matching pe.py cmd_can. The caller must
    also set PIN_OD for `pin` (open-drain), as the CAN demo does."""
    per = round(clk_hz / bitrate)
    return EngineConfig(serial=True, monitor=True, out_base=pin, out_cnt=1, set_base=pin, set_cnt=1,
                        in_base=pin, jmp_pin=pin, resync_pin=pin, resync_edge=1, bt_period=per,
                        bt_point=int(per * sample), stuff_n=5, crc_poly=0x4599, crc_width=15,
                        out_shr=True, in_shr=True, autopull=True, autopush=True)
