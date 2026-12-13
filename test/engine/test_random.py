"""Constrained-random lockstep: random instruction memory (every 20-bit
word is legal, including reserved opcodes), random configuration, random
pad inputs, random host FIFO and flag traffic. Any divergence between the
RTL and the golden model fails the test with the cycle and register."""
import os
import random

import cocotb

from harness import Lockstep
from rosetta.asm import Program
from rosetta.model import Config

SEEDS = int(os.environ.get("RANDOM_SEEDS", "200"))
CYCLES = int(os.environ.get("RANDOM_CYCLES", "1000"))


def random_word(rng):
    """Any 20-bit word is legal; bias fields so programs keep running and
    reach the interesting states (stalls, timeouts, deadlines, FIFO edges)."""
    op = rng.choices(range(16), weights=[8, 5, 6, 6, 6, 6, 6, 4, 6, 6, 1] + [0.2] * 5)[0]
    ds = rng.choice([0, 0, 0, rng.randrange(4), rng.randrange(32)])
    a = rng.randrange(2048)
    if op == 0x1 and rng.random() < 0.8:   # wait: mostly with timeout
        a |= 1 << 6
    if op == 0x6 and (a >> 8) == 7 and rng.random() < 0.9:  # set: rarely reserved dst
        a &= ~(1 << 8)
    if op == 0x8 and rng.random() < 0.8:   # tick: mostly short deadlines
        a = (a & 0x700) | rng.randrange(8)
    return (op << 16) | (ds << 11) | a


def random_program(rng):
    words = [random_word(rng) for _ in range(128)]
    p = Program(words=words)
    p.side_bits = rng.randrange(4)
    p.wrap_bottom = rng.randrange(128)
    p.wrap_top = rng.randrange(128)
    p.origin = 0
    return p


def random_config(rng):
    return Config(
        div=rng.choice([0, 0, 0, 1, 2]),
        out_base=rng.randrange(32), out_count=rng.randrange(33),
        set_base=rng.randrange(32), set_count=rng.randrange(9),
        side_base=rng.randrange(32), in_base=rng.randrange(32),
        jmp_pin=rng.randrange(32), flag_sel=rng.randrange(8),
        out_right=rng.randrange(2), in_right=rng.randrange(2),
        autopull=rng.randrange(2), autopush=rng.randrange(2),
        pull_thresh=rng.randrange(32), push_thresh=rng.randrange(32),
        engine_id=rng.randrange(4))


@cocotb.test()
async def random_lockstep(dut):
    for seed in range(SEEDS):
        rng = random.Random(seed)
        prog = random_program(rng)
        cfg = random_config(rng)
        ls = Lockstep(dut, prog, cfg)
        await ls.start(start_clock=(seed == 0))
        pads = rng.getrandbits(19)
        flip_p = rng.choice([0.01, 0.1, 0.3])   # per-pin toggle probability this seed
        for cyc in range(CYCLES):
            e = ls.model.eng
            restart = bool(e.halt) or rng.random() < 0.005
            for b in range(19):
                if rng.random() < flip_p:
                    pads ^= 1 << b
            push = rng.getrandbits(32) if rng.random() < 0.3 else None
            try:
                await ls.step(pads=pads, tx_push=push, rx_pop=rng.random() < 0.3,
                              fset=rng.getrandbits(8) if rng.random() < 0.05 else 0,
                              fclr=rng.getrandbits(8) if rng.random() < 0.05 else 0,
                              restart=restart)
            except AssertionError as e:
                raise AssertionError(f"seed {seed}: {e}") from None
    dut._log.info(f"{SEEDS} random programs x {CYCLES} cycles: RTL == model")
