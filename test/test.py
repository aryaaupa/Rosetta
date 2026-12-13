# SPDX-FileCopyrightText: © 2026 Arya Upadhyay
# SPDX-License-Identifier: Apache-2.0

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles


@cocotb.test()
async def test_safe_pin_state_after_reset(dut):
    """After reset, no bidirectional pin is driven and all outputs are low."""
    cocotb.start_soon(Clock(dut.clk, 20.8, unit="ns").start())

    dut.ena.value = 1
    dut.ui_in.value = 0
    dut.uio_in.value = 0
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 10)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 10)

    assert dut.uio_oe.value == 0, "bidirectional pins must be inputs after reset"
    assert dut.uo_out.value == 0, "outputs must be low after reset"
