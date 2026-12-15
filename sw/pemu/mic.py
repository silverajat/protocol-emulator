"""The LED board's I2S microphone (ICS-43434) read by the chip: config, sample decoding, levels.

The chip runs programs/i2s_mic.pio on one engine: it makes SCK and WS and reads the mic's data.
On the LED board the FPGA harness connects the mic while the chip drives uio6 (SCK) and uio7 (WS)
and not uio5: the mic's SD then comes back on uio5 (see fpga/ledboard_top.v). Nothing in the chip
was designed for I2S.
"""

import math

from .config import EngineConfig

SD, SCK, WS = 5, 6, 7
F_SCK = 1.6875e6          # 27 MHz / 16, as the LED board's own music firmware runs this mic


def config(clk_hz):
    div = max(0, round(clk_hz / (4 * F_SCK)) - 1)
    return EngineConfig(clkdiv=div, serial=True, clk=True, clk_pin=SCK, set_base=SCK, set_cnt=2, in_base=SD)


def frame_rate(clk_hz):
    """Kept samples per second (one frame in four)."""
    div = max(0, round(clk_hz / (4 * F_SCK)) - 1)
    return clk_hz / ((div + 1) * 4 * 64 + 40) / 4     # 64 SCK per frame plus a few instructions


def sample(word):
    """RX word -> 24-bit signed sample (bit 31 is the I2S delay bit)."""
    v = (word >> 7) & 0xFFFFFF
    return v - (1 << 24) if v & 0x800000 else v


def dbfs(samples):
    """RMS level in dB relative to full scale (the DC offset removed)."""
    if not samples:
        return -120.0
    m = sum(samples) / len(samples)
    rms = math.sqrt(sum((s - m) ** 2 for s in samples) / len(samples))
    return 20 * math.log10(max(rms, 1e-3) / (1 << 23))
