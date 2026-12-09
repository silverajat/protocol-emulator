# Room lights + power, 9 Dec 2026

The LED board (FPGA playing the chip) runs three engines at once: NEC IR receiver (engine 0), WS2812
strip fill (engine 1, `ws2812_fill.pio`: the engine fills all 115 LEDs from one colour word, because the
board's USB/UART bridge is too slow to feed one word per LED without gaps that latch the strip), and an
I2C master reading an INA228 (2 mOhm shunt) in the strip's 5 V line (engine 2). Brightness 50/255.
A projector's IR remote picks the mode. Script: `sw/lights_power.py`.

Average strip current per mode: off 0.053 A, red/green/blue ~0.23-0.24 A, breathe 0.235 A, cycle 0.286 A,
purple 0.300 A, cyan 0.316 A, white 0.374 A.

Two bugs found and fixed on the way: one-word-per-LED feeding latched the strip after LED 1 (fixed by
the fill program), and pausing mid-I2C-transaction hit the INA228's bus timeout (reads came back 0xFF);
each read is now pushed in one go.
