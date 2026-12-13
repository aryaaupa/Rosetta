"""Directed test: wait on rising / falling / any edge, with edge timestamps.

The program loops: wait rising -> record NOW; wait falling -> record NOW;
wait any edge -> record NOW. The test drives a known pad sequence and checks
(1) exactly which edges were captured and (2) that every timestamp is the
drive time + 3 ticks: 2 synchroniser flops + 1 tick for `mov isr, now`.
A fixed, documented latency is what lets the timing checker reason about
input-driven protocols.
"""
import cocotb

from harness import Lockstep
from rosetta.asm import assemble
from rosetta.model import Config

PROG = """
.program edges
loop:   wait 1 edge 0          ; rising edge on IN_BASE+0
        mov  isr, now
        push block
        wait 0 edge 0          ; falling edge
        mov  isr, now
        push block
        wait anyedge 0
        mov  isr, now
        push block
        jmp  loop
"""
IN_PIN = 5
EDGE_LATENCY = 3

# (cycle, new level). Edge list: rise@40 fall@70 rise@95 fall@130 rise@131
# (one-cycle low glitch) fall@160 rise@200.
SCHEDULE = [(40, 1), (70, 0), (95, 1), (130, 0), (131, 1), (160, 0), (200, 1)]
# Which edges the program consumes, in order:
#   rising wait  <- rise@40
#   falling wait <- fall@70
#   any wait     <- rise@95
#   rising wait  <- fall@130 is not rising; rise@131 is (glitch still seen)
#   falling wait <- fall@160
#   any wait     <- rise@200
CONSUMED = [0, 1, 2, 4, 5, 6]


@cocotb.test()
async def edge_waits_and_timestamps(dut):
    prog = assemble(PROG)
    ls = Lockstep(dut, prog, Config(in_base=IN_PIN))
    await ls.start()
    level, drive_now, stamps = 0, [], []
    sched = dict(SCHEDULE)
    for cyc in range(260):
        if cyc in sched:
            level = sched[cyc]
            drive_now.append(ls.model.eng.now)
        pop = not ls.model.rx.empty
        if pop:
            stamps.append(ls.model.rx.head)
        await ls.step(pads=level << IN_PIN, rx_pop=pop)
    expected = [drive_now[i] + EDGE_LATENCY for i in CONSUMED]
    assert stamps == expected, f"timestamps {stamps}, expected {expected}"
    dut._log.info(f"{len(stamps)} edges captured at exactly drive+{EDGE_LATENCY} ticks")
