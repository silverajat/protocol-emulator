# SPDX-FileCopyrightText: © 2026 Rajat Gupta
# SPDX-License-Identifier: Apache-2.0
#
# The chip reading an I2S microphone (i2s_mic.pio), on the RTL. sw/mic_model_check.py runs it on the
# golden model against a model of the ICS-43434; that run is recorded clock by clock and replayed
# into the RTL core, which must drive the same pins and return the same bus reads on every clock.

import os
import sys

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import FallingEdge, ReadOnly

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'sw'))
import mic_model_check  # noqa: E402

GL = os.environ.get('GATES') == 'yes'


def val(sig, what, cyc):
    v = sig.value
    if not v.is_resolvable:
        raise AssertionError(f'clock {cyc}: {what}: X/Z')
    return int(v)


@cocotb.test(skip=GL)
async def i2s_mic_lockstep(dut):
    """I2S microphone: RTL == model on every clock, and the samples are what the mic sent."""
    ok, board, got = mic_model_check.scenario(n=24, record=True)
    assert ok
    tr = board.trace
    dut._log.info(f'model: {len(got)} samples read correctly in {len(tr)} clocks; replaying into the RTL')
    cocotb.start_soon(Clock(dut.clk, 10, unit='ns').start())
    dut.ena.value = 1
    dut.ui_in.value = 0b010
    dut.uio_in.value = 0
    for _ in range(4):
        await FallingEdge(dut.clk)
        dut.rst_n.value = 0
    prev = None
    for i, (ui, uio, we, re, addr, wdata, rd, uio_out, uio_oe, uo_gp) in enumerate(tr):
        await FallingEdge(dut.clk)
        if prev is not None:
            for sig, want, what in ((dut.c_uio_out, prev[7], 'uio_out'), (dut.c_uio_oe, prev[8], 'uio_oe'),
                                    (dut.c_uo_gp, prev[9], 'uo_gp')):
                got_v = val(sig, what, i)
                if got_v != want:
                    raise AssertionError(f'clock {i}: {what}: rtl 0x{got_v:x} model 0x{want:x}')
        dut.rst_n.value = 1
        dut.c_ui_in.value = ui
        dut.c_uio_in.value = uio
        dut.c_we.value = we
        dut.c_re.value = re
        dut.c_addr.value = addr
        dut.c_wdata.value = wdata
        if not we:
            await ReadOnly()
            g = val(dut.c_rdata, 'bus read', i)
            if g != rd:
                raise AssertionError(f'clock {i}: bus read @0x{addr:02x}: rtl 0x{g:x} model 0x{rd:x}')
        prev = tr[i]
    dut._log.info(f'RTL matched the model on all {len(tr)} clocks')
