# SPDX-FileCopyrightText: © 2026 Rajat Gupta
# SPDX-License-Identifier: Apache-2.0
#
# The chip as a low-speed USB keyboard, on the RTL.
#
# sw/usb_model_check.py runs the whole story on the golden model: a pin-level USB host enumerates
# the chip (usb_dev_rx.pio + usb_dev_tx.pio, loaded and fed by the laptop code in pemu/usb.py)
# and reads the keys it types. Here that run is recorded clock by clock (pin inputs and host bus
# traffic) and replayed into the RTL core, which must drive the same pins and return the same bus
# reads on every clock. Since the host and the laptop only ever react to those, the RTL would have
# taken the exact same path: it enumerates and types too.

import os
import sys

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import FallingEdge, ReadOnly

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'sw'))
import usb_model_check  # noqa: E402

GL = os.environ.get('GATES') == 'yes'


def val(sig, what, cyc):
    v = sig.value
    if not v.is_resolvable:
        raise AssertionError(f'clock {cyc}: {what}: X/Z')
    return int(v)


@cocotb.test(skip=GL)
async def usb_keyboard_lockstep(dut):
    """USB keyboard enumeration + typing: RTL == model on every clock."""
    host, board = usb_model_check.scenario('hi!', gap=300, reset_bits=300, log=lambda *a: None, record=True)
    assert host.result == 'hi!' and not board.fights
    tr = board.trace
    dut._log.info(f'model: enumerated and typed "{host.result}" in {len(tr)} clocks; replaying into the RTL')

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
                got = val(sig, what, i)
                if got != want:
                    raise AssertionError(f'clock {i}: {what}: rtl 0x{got:x} model 0x{want:x}')
        dut.rst_n.value = 1
        dut.c_ui_in.value = ui
        dut.c_uio_in.value = uio
        dut.c_we.value = we
        dut.c_re.value = re
        dut.c_addr.value = addr
        dut.c_wdata.value = wdata
        if not we:
            await ReadOnly()
            got = val(dut.c_rdata, 'bus read', i)
            if got != rd:
                raise AssertionError(f'clock {i}: bus read @0x{addr:02x}: rtl 0x{got:x} model 0x{rd:x}')
        prev = tr[i]
        if i % 100_000 == 0:
            dut._log.info(f'{i} clocks')
    dut._log.info(f'RTL matched the model on all {len(tr)} clocks')
