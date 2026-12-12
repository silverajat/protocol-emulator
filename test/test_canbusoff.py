# SPDX-FileCopyrightText: © 2026 Rajat Gupta
# SPDX-License-Identifier: Apache-2.0
#
# Targeted CAN bus-off attack (sw/programs/can_busoff.pio) on the RTL, against bit-level model
# nodes on the same bus as test_can.py. The chip watches for one chosen identifier and drives
# dominant over that transmitter's bits after arbitration; frames with any other identifier are
# left untouched. A security-testing capability, exercised here only against a model bus.
#
# This test checks the RTL-specific logic: the engine receives a frame, destuffs it, compares the
# identifier to the armed target, and drives dominant only when they match. Whether a single
# injected run tips that particular frame into a bit error (and the 32-hit climb to bus-off) is a
# CAN error-counter consequence, and is covered on the golden model in sw/can_attack_check.py and
# will be measured on real hardware against PCAN-View.

import os

import cocotb
from cocotb.triggers import ClockCycles

from chip import setup, prog, R
from can_bus import CanBus, CanNode
from pemu import EngineConfig, canattack
from pemu.can import Frame

BIT = int(os.environ.get('CAN_BIT', '40'))   # clocks per bit
SP = BIT * 3 // 4
BUSOFF = prog('can_busoff', origin=0)
GL = os.environ.get('GATES') == 'yes'

TARGET = 0x123
OTHER = 0x456
HOLD = 5                                      # drive dominant for HOLD + 1 = 6 bits (one error-flag span)


def busoff_cfg(bit=BIT, sp=SP):
    # monitor mode on the test bus's TX=uo2 / RX=ui3 split (CanBus loops one to the other),
    # the same wiring test_can.py uses for can.pio.
    return EngineConfig(serial=True, monitor=True, out_base=R.uo(2), out_cnt=1, set_base=R.uo(2),
                        set_cnt=1, in_base=R.ui(3), jmp_pin=R.ui(3), resync_pin=R.ui(3), resync_edge=1,
                        bt_period=bit, bt_point=sp, stuff_n=5, crc_poly=0x4599, crc_width=15,
                        out_shr=True, in_shr=True)


async def arm(dut):
    chip = await setup(dut)
    bus = CanBus(dut, chip, BIT)
    victim = CanNode(bus, 'victim', ack=False)   # the node under attack; sends, does not ACK
    CanNode(bus, 'acker', ack=True)              # a third node that ACKs good frames
    await chip.load(0, busoff_cfg(), BUSOFF)
    await chip.write(R.CTRL, 0x1)                 # enable engine 0
    await chip.write(R.TXF(0), [canattack.target_word(TARGET), HOLD])
    await ClockCycles(dut.clk, 12 * BIT)
    return chip, victim


async def send_and_count_hits(dut, chip, victim, ident, data):
    """Queue one frame on the victim, let it run, and return (hits logged by the chip, send result)."""
    victim.queue.append(Frame(ident, data))
    for _ in range(300):
        await ClockCycles(dut.clk, BIT)
        if victim.sent:
            break
    await ClockCycles(dut.clk, 20 * BIT)         # let the chip push its hit timestamp
    hits = 0
    while not (await chip.read(R.STATUS)) & 1:    # bit 0 = engine-0 RX FIFO empty
        await chip.read(R.RXF(0))
        hits += 1
    result = victim.sent[-1][1] if victim.sent else 'nothing'
    return hits, result


@cocotb.test(skip=GL)
async def busoff_selective(dut):
    """The RTL leaves other identifiers alone and injects dominant on the target."""
    chip, victim = await arm(dut)

    # A non-target identifier passes untouched: the chip logs no hit and the frame is ACKed.
    hits, result = await send_and_count_hits(dut, chip, victim, OTHER, b'\x11\x22')
    dut._log.info(f'other id 0x{OTHER:03x}: chip hits={hits}, victim result={result}')
    assert hits == 0, f'chip wrongly attacked a non-target frame ({hits} hits)'
    assert result == 'acked', f'non-target frame should pass and be ACKed, got {result}'

    # The target identifier is attacked: the chip matches the ID and drives dominant (one logged hit
    # per attempt). On a real node each hit raises the transmit-error counter by 8 (see module docstring).
    hits, result = await send_and_count_hits(dut, chip, victim, TARGET, b'\xAA')
    dut._log.info(f'target id 0x{TARGET:03x}: chip hits={hits}, victim result={result}')
    assert hits >= 1, 'chip did not match and attack the target frame'
