# SPDX-FileCopyrightText: © 2026 Arya Upadhyay
# SPDX-License-Identifier: Apache-2.0
"""Chip-level tests through the host SPI port. Pins only, so these also
run on the gate-level netlist (make GATES=yes)."""
import os
import random

import cocotb
from cocotb.triggers import ClockCycles

from chip import Chip, GLOBAL, decode_uart
from rosetta.model import Config

FW = os.path.join(os.path.dirname(__file__), "../firmware")
NUM_ENGINES = 2


def fw(name):
    return open(os.path.join(FW, name)).read()


@cocotb.test()
async def test_safe_pin_state_after_reset(dut):
    chip = Chip(dut)
    await chip.reset()
    assert dut.uio_oe.value == 0, "bidirectional pins must be inputs after reset"
    assert (int(dut.uo_out.value) >> 1) == 0, "outputs (except HMISO) must be low after reset"


@cocotb.test()
async def test_id_and_version(dut):
    chip = Chip(dut)
    await chip.reset()
    ver, ident = await chip.read(GLOBAL + 0x0E, 2)
    assert (ver, ident) == (0x04, 0x52), f"read version/id {ver:#x}/{ident:#x}"
    await chip.write(GLOBAL + 0x06, [0xA5])
    assert (await chip.read(GLOBAL + 0x06))[0] == 0xA5, "IRQ mask register readback"


@cocotb.test()
async def test_all_engines_uart_at_once(dut):
    """Every engine runs the same UART firmware at a different bit rate on its
    own pin (P13, P14, ...) simultaneously. Every byte must decode."""
    chip = Chip(dut)
    await chip.reset()
    rates = [20, 31, 40][:NUM_ENGINES]             # clocks per bit
    rng = random.Random(7)
    payloads = [[rng.randrange(256) for _ in range(3)] for _ in range(NUM_ENGINES)]
    for e in range(NUM_ENGINES):
        prog = await chip.load(e, fw("uart_tx.ros"))
        pin = 13 + e
        await chip.configure(e, prog, Config(set_base=pin, set_count=1, out_base=pin,
                                             out_count=1, out_right=1), pin_mask=1 << pin)
        await chip.push_words(e, [rates[e], payloads[e][0]])   # fills the 2-deep FIFO
    chip.start_capture()
    await chip.start((1 << NUM_ENGINES) - 1)
    for e in range(NUM_ENGINES):                   # stream the rest while running
        await chip.push_words(e, payloads[e][1:])
    await ClockCycles(dut.clk, 40 * 11 * 3 + 400)
    chip.stop_capture()
    for e in range(NUM_ENGINES):
        got, how = decode_uart(f"chip_uart{e}", chip.pin_trace(13 + e), rates[e])
        assert got == payloads[e], f"engine {e}: {how} decoded {got}, sent {payloads[e]}"
        dut._log.info(f"engine {e} @ {rates[e]} clk/bit: {how} decoded {got}")


@cocotb.test()
async def test_bank_ownership_fault(dut):
    """An engine that runs into a bank it does not own must halt with ERR."""
    chip = Chip(dut)
    await chip.reset()
    prog = await chip.load(0, "loop: jmp loop")           # bank 0, owned by engine 0
    await chip.configure(1, prog, Config(), pin_mask=0)    # engine 1 starts in bank 0
    await chip.start(0x2)
    await ClockCycles(dut.clk, 20)
    st = await chip.status(1)
    assert st & 0xC0 == 0xC0, f"engine 1 status {st:#x}: expected HALT|ERR"
    # Hand bank 0 to engine 1 and restart: now it runs.
    await chip.write(GLOBAL + 0x07, [0b11100101])          # banks 0,1 -> engine 1
    await chip.start(0x2)
    await ClockCycles(dut.clk, 20)
    st = await chip.status(1)
    assert st & 0xC0 == 0, f"engine 1 status {st:#x}: expected running"


@cocotb.test()
async def test_open_drain(dut):
    """P0 in open-drain mode: data 0 pulls low, data 1 releases (never drives high)."""
    chip = Chip(dut)
    await chip.reset()
    prog = await chip.load(0, """
        set pindirs, 1
    top: set pins, 0 [31]
        set pins, 1 [31]
        jmp top
    """)
    await chip.configure(0, prog, Config(set_base=0, set_count=1), pin_mask=1)
    await chip.write(GLOBAL + 0x05, [0x01])
    chip.start_capture()
    await chip.start(0x1)
    await ClockCycles(dut.clk, 300)
    chip.stop_capture()
    states = {((uio & 1), (oe & 1)) for _, uio, oe in chip.capture}
    assert (1, 1) not in states, "open-drain pin was driven high"
    assert (0, 1) in states and (0, 0) in states, f"expected both pull-low and release, saw {states}"
