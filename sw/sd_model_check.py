"""Checks pe.py sdcard against a simple SD-card model (SPI slave) on the virtual board. Slow: a few minutes."""
import sys, types; sys.path.insert(0, 'sw')
import pe
from pemu.board import ModelBoard
from pemu.host import Host
CID = [0x03,0x53,0x44,0x53,0x4E,0x36,0x34,0x47,0x80,0x12,0x34,0x56,0x78,0x01,0x6A,0x01]
CSD = [0x40,0x0E,0,0x32,0x5B,0x59,0,0x00,0xED,0xC3,0x7F,0x80,0x0A,0x40,0,0x01]
class Card(ModelBoard):
    def __init__(s):
        super().__init__(); s.prev_sck=0; s.inb=0; s.nb=0; s.out=[]; s.cur=0xFF; s.bit=7; s.frame=[]; s.acmd=0; s.app=False
    def _pins(s):
        ui, uio = super()._pins()
        sck, cs, mosi = uio>>2&1, uio>>3&1, uio>>4&1
        if cs:
            s.bit, s.nb, s.prev_sck = 7, 0, sck
            s.cur = 0xFF
            return ui, uio | (1<<5)
        if sck and not s.prev_sck:                     # rising: sample
            s.inb = (s.inb<<1 | mosi) & 0xFF; s.nb += 1
            if s.nb == 8:
                s.nb = 0
                if not cs: s.byte(s.inb)
        if not sck and s.prev_sck:                     # falling: next out bit
            s.bit -= 1
            if s.bit < 0:
                s.bit = 7; s.cur = s.out.pop(0) if s.out else 0xFF
        s.prev_sck = sck
        miso = (s.cur >> s.bit) & 1 if not cs else 1
        uio = (uio & ~(1<<5)) | (miso<<5)
        return ui, uio
    def byte(s, b):
        if not s.frame and not (b & 0xC0 == 0x40): return
        s.frame.append(b)
        if len(s.frame) == 6:
            n = s.frame[0] & 0x3F; s.frame=[]
            r = {0:[1], 8:[1,0,0,1,0xAA], 58:[0,0xC0,0xFF,0x80,0]}.get(n)
            if n == 55: r=[1]; s.app=True
            elif n == 41 and s.app: s.acmd += 1; r=[0 if s.acmd>=1 else 1]; s.app=False
            elif n == 10: r=[0,0xFF,0xFE]+CID+[0x11,0x22]
            elif n == 9: r=[0,0xFF,0xFE]+CSD+[0x33,0x44]
            s.out += [0xFF] + (r or [0x05])
b = Card(); h = Host(b)
print(pe.cmd_sdcard(h, types.SimpleNamespace(khz=400)))
