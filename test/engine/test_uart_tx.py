"""UART TX: firmware/uart_tx.ros on one engine.
Oracle 1: sigrok's uart decoder must recover the exact bytes sent.
Oracle 2: every bit cell must be exactly X engine ticks long.
Oracle 3: RTL and golden model agree on every register every clock."""
import os
import random

import cocotb

from harness import Lockstep, write_vcd, sigrok_decode, CLK_NS
from rosetta.asm import assemble
from rosetta.model import Config

FW = os.path.join(os.path.dirname(__file__), "../../firmware/uart_tx.ros")
TX_PIN = 13  # P13 = uo_out[2]


async def run_uart(dut, ticks_per_bit, payload, div=0):
    prog = assemble(open(FW).read())
    cfg = Config(set_base=TX_PIN, set_count=1, out_base=TX_PIN, out_count=1,
                 out_right=1, div=div)
    ls = Lockstep(dut, prog, cfg)
    await ls.start()
    queue = [ticks_per_bit] + list(payload)
    bit_clocks = ticks_per_bit * (div + 1)
    budget = (len(payload) * 11 + 4) * bit_clocks + 200
    for _ in range(budget):
        push = None
        if queue and not ls.model.tx.full:
            push = queue.pop(0)
        await ls.step(tx_push=push)
    assert not queue, "TX FIFO never drained"

    # Oracle 2: exact bit timing. Every TX edge must sit on the bit grid
    # anchored at the first start-bit edge of each frame.
    tx = [((o >> TX_PIN) & 1) if (e >> TX_PIN) & 1 else 1 for o, e in ls.trace]
    edges = [i for i in range(1, len(tx)) if tx[i] != tx[i - 1]]
    assert edges, "no activity on TX"
    frame_start = None
    for i in edges:
        if tx[i] == 0 and (frame_start is None or i - frame_start >= 10 * bit_clocks):
            frame_start = i
        off = i - frame_start
        assert off % bit_clocks == 0, f"edge at cycle {i} is {off % bit_clocks} clocks off the bit grid"

    # Oracle 1: sigrok decodes the bytes.
    vcd = f"uart_{ticks_per_bit}_{div}.vcd"
    write_vcd(vcd, ls.trace, {"TX": TX_PIN})
    baud = round(1e9 / (CLK_NS * bit_clocks))
    got = sigrok_decode(vcd, f"uart:rx=TX:baudrate={baud}:format=hex", "uart=rx-data")
    got = [int(g, 16) for g in got]
    assert got == list(payload), f"sigrok decoded {got}, expected {list(payload)}"
    dut._log.info(f"X={ticks_per_bit} div={div}: sigrok decoded {len(got)} bytes, timing exact")


@cocotb.test()
async def uart_1mbaud(dut):
    await run_uart(dut, 48, [0x55, 0x00, 0xFF, 0xA5, 0x3C, 0x81])


@cocotb.test()
async def uart_odd_divisor(dut):
    rng = random.Random(1)
    await run_uart(dut, 37, [rng.randrange(256) for _ in range(8)])


@cocotb.test()
async def uart_minimum_divisor(dut):
    """X = 4 is the smallest divisor the timing analysis allows (12 Mbaud at 48 MHz)."""
    rng = random.Random(2)
    await run_uart(dut, 4, [rng.randrange(256) for _ in range(16)])


@cocotb.test()
async def uart_with_clock_divider(dut):
    rng = random.Random(3)
    await run_uart(dut, 10, [rng.randrange(256) for _ in range(6)], div=4)
