"""Shared cocotb harness: drives rosetta_engine_tb and the Python golden model
in lockstep, comparing all architectural state on every clock."""
import os
import subprocess
import tempfile
from dataclasses import fields

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import FallingEdge, ReadOnly, RisingEdge

from rosetta.model import Config, EngineHarness

CLK_PS = 20834  # 48 MHz (even number of ps for cocotb)
CLK_NS = CLK_PS / 1000
STATE = ["pc", "x", "y", "isr", "osr", "isrc", "osrc", "now", "dl", "dcnt", "crc", "run", "q"]


class Lockstep:
    def __init__(self, dut, program, cfg: Config):
        self.dut = dut
        self.model = EngineHarness(cfg, program)
        self.cfg = self.model.eng.cfg
        self.program = program
        self.cycle = 0
        self.trace = []  # (pads_out, pads_oe) per cycle, after the edge

    async def start(self, start_clock=True):
        """start_clock: True once per cocotb test (cocotb stops the clock
        coroutine at the end of each test); False when reusing it."""
        d = self.dut
        if start_clock:
            cocotb.start_soon(Clock(d.clk, CLK_PS, unit="ps").start())
        d.rst_n.value = 0
        d.cfg_restart.value = 0
        for f in fields(Config):
            sig = getattr(d, "cfg_" + f.name, None)
            if sig is not None:
                sig.value = getattr(self.cfg, f.name)
        d.imem_we.value = 0
        d.host_tx_push.value = 0
        d.host_tx_data.value = 0
        d.host_rx_pop.value = 0
        d.host_fset.value = 0
        d.host_fclr.value = 0
        d.pads_in.value = 0
        await FallingEdge(d.clk)
        for i, w in enumerate(self.model.eng.imem):
            d.imem_we.value = 1
            d.imem_waddr.value = i
            d.imem_wdata.value = w
            await FallingEdge(d.clk)
        d.imem_we.value = 0
        # cfg_start_pc only applies on restart; reset leaves PC at 0, so
        # programs loaded elsewhere start via a restart pulse.
        d.rst_n.value = 1
        self.model.eng.pc = 0
        if self.cfg.start_pc:
            d.cfg_restart.value = 1
            await FallingEdge(d.clk)
            d.cfg_restart.value = 0
            self.model.eng.restart()

    async def step(self, pads=0, tx_push=None, rx_pop=False, fset=0, fclr=0, restart=False):
        d, m = self.dut, self.model
        d.pads_in.value = pads
        d.host_tx_push.value = int(tx_push is not None)
        d.host_tx_data.value = tx_push or 0
        d.host_rx_pop.value = int(rx_pop)
        d.host_fset.value = fset
        d.host_fclr.value = fclr
        d.cfg_restart.value = int(restart)
        await RisingEdge(d.clk)
        m.clock(pads, tx_push, rx_pop, fset, fclr, restart)
        await ReadOnly()
        self.check()
        self.trace.append((int(d.pads_out.value), int(d.pads_oe.value)))
        self.cycle += 1
        await FallingEdge(d.clk)

    def check(self):
        d, e = self.dut, self.model.eng
        errs = []
        for k in STATE:
            rtl = int(getattr(d, "dbg_" + k).value)
            mod = getattr(e, k)
            if rtl != mod:
                errs.append(f"{k}: rtl={rtl:#x} model={mod:#x}")
        st = int(d.dbg_status.value) & 0xCF
        if st != (e.status(0, 0) & 0xCF):
            errs.append(f"status: rtl={st:#x} model={e.status(0, 0):#x}")
        if int(d.pads_out.value) != e.pins_visible():
            errs.append(f"pads_out: rtl={int(d.pads_out.value):#x} model={e.pins_visible():#x}")
        if int(d.pads_oe.value) != e.oer & 0x7FFFF:
            errs.append(f"pads_oe: rtl={int(d.pads_oe.value):#x} model={e.oer:#x}")
        if int(d.flags.value) != self.model.flags:
            errs.append(f"flags: rtl={int(d.flags.value):#x} model={self.model.flags:#x}")
        if int(d.host_tx_count.value) != len(self.model.tx.q):
            errs.append(f"tx fifo count: rtl={int(d.host_tx_count.value)} model={len(self.model.tx.q)}")
        rx_empty = int(d.host_rx_empty.value)
        if rx_empty != int(self.model.rx.empty) or (not rx_empty and int(d.host_rx_head.value) != self.model.rx.head):
            errs.append("rx fifo mismatch")
        assert not errs, f"lockstep mismatch at cycle {self.cycle}: " + "; ".join(errs)


def write_vcd(path, samples, pins, clk_ns=CLK_NS):
    """Write a VCD with one wire per named pin, from per-cycle pad samples.
    `pins` maps name -> pin index. Value = driven output if oe else idle-high
    (models an external pull-up), so open-drain buses decode correctly."""
    ps = int(round(clk_ns * 1000))
    ids = {name: chr(33 + i) for i, name in enumerate(pins)}
    with open(path, "w") as f:
        f.write("$timescale 1ps $end\n$scope module top $end\n")
        for name, ident in ids.items():
            f.write(f"$var wire 1 {ident} {name} $end\n")
        f.write("$upscope $end\n$enddefinitions $end\n")
        last = {}
        for i, (out, oe) in enumerate(samples):
            changes = []
            for name, idx in pins.items():
                v = (out >> idx) & 1 if (oe >> idx) & 1 else 1
                if last.get(name) != v:
                    changes.append(f"{v}{ids[name]}")
                    last[name] = v
            if changes or i == len(samples) - 1:
                f.write(f"#{i * ps}\n" + "\n".join(changes) + ("\n" if changes else ""))


def sigrok_decode(vcd_path, decoder_args, annotation):
    """Run sigrok-cli on a VCD and return the annotation lines it prints."""
    cmd = ["sigrok-cli", "-I", "vcd", "-i", vcd_path, "-P", decoder_args, "-A", annotation]
    out = subprocess.run(cmd, capture_output=True, text=True, check=True).stdout
    return [ln.split(":", 1)[1].strip() if ":" in ln else ln.strip() for ln in out.splitlines() if ln.strip()]
