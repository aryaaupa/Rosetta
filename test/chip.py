"""Chip-level test helpers: a bit-banged host SPI master (what the demo
board's RP2350 will do), program loading, engine configuration, pin
capture, and protocol decoding with sigrok (or an independent fallback
decoder when sigrok-cli is not installed, e.g. in the gate-level CI job).

Only top-level pins are touched, so every test also runs on the
gate-level netlist."""
import shutil
import subprocess

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, FallingEdge, ReadOnly

from rosetta.asm import assemble
from rosetta.model import Config

CLK_PS = 20834            # 48 MHz
CLK_NS = CLK_PS / 1000
SPI_HALF = 5              # HSCK = clk / 10

FIFO_DEPTH = 2
ENG_CFG = 0x1000
ENG_BP = 0x1800
ENG_DATA = 0x2000
GLOBAL = 0x3000


class Chip:
    def __init__(self, dut):
        self.dut = dut
        self.ui = 0b001        # HCS_n high, HSCK low
        self.capture = []      # per-clock (uo_out, uio_out, uio_oe)
        self._capturing = False

    # ---------------------------------------------------------- basics
    async def reset(self):
        d = self.dut
        cocotb.start_soon(Clock(d.clk, CLK_PS, unit="ps").start())
        d.ena.value = 1
        d.ui_in.value = self.ui
        d.uio_in.value = 0
        d.rst_n.value = 0
        await ClockCycles(d.clk, 10)
        d.rst_n.value = 1
        await ClockCycles(d.clk, 5)

    def _ui(self, bit, val):
        self.ui = (self.ui & ~(1 << bit)) | (int(val) << bit)
        self.dut.ui_in.value = self.ui

    def set_inputs(self, p8_12):
        """Drive P8..P12 (ui_in[7:3])."""
        self.ui = (self.ui & 0x07) | ((p8_12 & 0x1F) << 3)
        self.dut.ui_in.value = self.ui

    # ---------------------------------------------------------- SPI master
    async def _xfer_byte(self, out):
        d, got = self.dut, 0
        for i in range(7, -1, -1):
            self._ui(2, (out >> i) & 1)
            await ClockCycles(d.clk, SPI_HALF)
            got = (got << 1) | (int(d.uo_out.value) & 1)   # sample just before the rising edge
            self._ui(1, 1)
            await ClockCycles(d.clk, SPI_HALF)
            self._ui(1, 0)
        return got

    async def _transaction(self, cmd, addr, data=None, nread=0):
        self._ui(0, 0)
        await ClockCycles(self.dut.clk, SPI_HALF)
        for b in (cmd, addr >> 8, addr & 0xFF):
            await self._xfer_byte(b)
        res = []
        for b in data or []:
            await self._xfer_byte(b)
        for _ in range(nread):
            res.append(await self._xfer_byte(0))
        await ClockCycles(self.dut.clk, SPI_HALF)
        self._ui(0, 1)
        await ClockCycles(self.dut.clk, SPI_HALF)
        return res

    async def write(self, addr, data):
        await self._transaction(0x02, addr, data=list(data))

    async def read(self, addr, n=1):
        return await self._transaction(0x03, addr, nread=n)

    # ---------------------------------------------------------- engines
    async def load(self, engine, source, bank=None):
        """Assemble `source` into bank `bank` (default: the engine's own bank)."""
        bank = engine if bank is None else bank
        prog = assemble(source, origin=32 * bank)
        data = []
        for w in prog.words:
            data += [w & 0xFF, (w >> 8) & 0xFF, (w >> 16) & 0x0F, 0]
        await self.write(4 * prog.origin, data)
        return prog

    async def configure(self, engine, prog, cfg: Config, pin_mask):
        r02 = (prog.side_bits | cfg.out_right << 2 | cfg.in_right << 3 |
               cfg.autopull << 4 | cfg.autopush << 5)
        regs = [cfg.div & 0xFF, cfg.div >> 8, r02, cfg.out_base, cfg.out_count,
                cfg.set_base, cfg.set_count, cfg.side_base, cfg.in_base, cfg.jmp_pin,
                cfg.flag_sel, cfg.pull_thresh, cfg.push_thresh, prog.wrap_bottom,
                prog.wrap_top, prog.origin, pin_mask & 0xFF, (pin_mask >> 8) & 0xFF,
                (pin_mask >> 16) & 0x07]
        await self.write(ENG_CFG + 0x20 * engine, regs)

    async def configure_pipe(self, engine, cfg: Config):
        """Write the 23 bit-pipe bytes (docs/REGISTERS.md) from a model Config."""
        regs = [cfg.crc_poly & 0xFF, cfg.crc_poly >> 8, cfg.crc_init & 0xFF, cfg.crc_init >> 8,
                cfg.crc_res & 0xFF, cfg.crc_res >> 8, (cfg.crc_feed << 4) | cfg.crc_wm1,
                (cfg.run_mode << 4) | cfg.run_n]
        regs += [(cfg.cell_tt >> 8 * k) & 0xFF for k in range(4)]
        for k in range(4):
            sel = (cfg.cell_sel >> 9 * k) & 0x1FF
            regs += [sel & 0x3F, sel >> 6]
        regs += [(cfg.cell_ce << 4) | cfg.cell_reg, cfg.ovr0, cfg.ovr1]
        await self.write(ENG_BP + 0x20 * engine, regs)

    async def start(self, mask):
        await self.write(GLOBAL + 1, [mask])                 # restart: PC <- START_PC
        cur = (await self.read(GLOBAL + 0))[0]
        await self.write(GLOBAL + 0, [cur | mask])           # enable

    async def push(self, engine, word):
        await self.write(ENG_DATA + 0x10 * engine, list((word & 0xFFFFFFFF).to_bytes(4, "little")))

    async def pop(self, engine):
        return int.from_bytes(bytes(await self.read(ENG_DATA + 0x10 * engine + 4, 4)), "little")

    async def push_words(self, engine, words):
        """Push all `words`, bursting as many as fit each time (TX window wraps)."""
        words = list(words)
        while words:
            tx, _ = await self.counts(engine)
            n = min(FIFO_DEPTH - tx, len(words))
            if n:
                data = b"".join((w & 0xFFFFFFFF).to_bytes(4, "little") for w in words[:n])
                await self.write(ENG_DATA + 0x10 * engine, list(data))
                words = words[n:]

    async def pop_available(self, engine):
        """Pop every word currently in the RX FIFO in one burst (RX window wraps)."""
        _, rx = await self.counts(engine)
        if not rx:
            return []
        raw = bytes(await self.read(ENG_DATA + 0x10 * engine + 4, 4 * rx))
        return [int.from_bytes(raw[4 * i:4 * i + 4], "little") for i in range(rx)]

    async def pop_words(self, engine, n, timeout_clocks=200000):
        got, waited = [], 0
        while len(got) < n:
            got += await self.pop_available(engine)
            waited += 1000
            assert waited < timeout_clocks * 10, f"timed out waiting for {n} RX words"
        return got

    async def counts(self, engine):
        v = (await self.read(ENG_DATA + 0x10 * engine + 8))[0]
        return v & 7, (v >> 4) & 7     # tx count, rx count

    async def status(self, engine):
        return (await self.read(ENG_DATA + 0x10 * engine + 9))[0]

    # ---------------------------------------------------------- pin capture
    def start_capture(self):
        self.capture = []
        self._capturing = True
        cocotb.start_soon(self._capture_loop())

    def stop_capture(self):
        self._capturing = False

    async def _capture_loop(self):
        d = self.dut
        while self._capturing:
            await FallingEdge(d.clk)
            await ReadOnly()
            self.capture.append((int(d.uo_out.value), int(d.uio_out.value), int(d.uio_oe.value)))

    def pin_trace(self, pin, pullup=True):
        """Level of protocol pin P<pin> per captured clock, as seen on the wire."""
        out = []
        for uo, uio, oe in self.capture:
            if pin >= 13:
                out.append((uo >> (pin - 11)) & 1)
            elif pin < 8:
                driven = (oe >> pin) & 1
                out.append((uio >> pin) & 1 if driven else int(pullup))
            else:
                raise ValueError("P8..P12 are inputs")
        return out


# -------------------------------------------------------------- decoding
def have_sigrok():
    return shutil.which("sigrok-cli") is not None


def write_vcd(path, traces, ps=CLK_PS):
    """traces: dict name -> list of 0/1 per sample; `ps` = sample period."""
    names = list(traces)
    ids = {n: chr(33 + i) for i, n in enumerate(names)}
    length = max(len(t) for t in traces.values())
    with open(path, "w") as f:
        f.write("$timescale 1ps $end\n$scope module top $end\n")
        for n in names:
            f.write(f"$var wire 1 {ids[n]} {n} $end\n")
        f.write("$upscope $end\n$enddefinitions $end\n")
        last = {}
        for i in range(length):
            ch = [f"{traces[n][i]}{ids[n]}" for n in names if last.get(n) != traces[n][i]]
            for n in names:
                last[n] = traces[n][i]
            if ch or i == length - 1:
                f.write(f"#{i * ps}\n" + "".join(c + "\n" for c in ch))


def sigrok(vcd, decoder, annotation):
    out = subprocess.run(["sigrok-cli", "-I", "vcd", "-i", vcd, "-P", decoder, "-A", annotation],
                         capture_output=True, text=True, check=True).stdout
    return [ln.split(":", 1)[1].strip() for ln in out.splitlines() if ":" in ln]


def uart_fallback(trace, clocks_per_bit):
    """Minimal independent UART decoder (8N1, LSB first, mid-bit sampling)."""
    res, i = [], 1
    while i < len(trace):
        if trace[i - 1] == 1 and trace[i] == 0:
            mid = i + clocks_per_bit // 2
            if mid + 9 * clocks_per_bit >= len(trace):
                break
            if trace[mid] == 0:
                b = sum(trace[mid + (k + 1) * clocks_per_bit] << k for k in range(8))
                if trace[mid + 9 * clocks_per_bit] == 1:
                    res.append(b)
                i = mid + 9 * clocks_per_bit
        i += 1
    return res


def decode_uart(name, trace, clocks_per_bit):
    if not have_sigrok():
        return uart_fallback(trace, clocks_per_bit), "fallback decoder"
    write_vcd(f"{name}.vcd", {"TX": trace})
    baud = round(1e9 / (CLK_NS * clocks_per_bit))
    got = sigrok(f"{name}.vcd", f"uart:rx=TX:baudrate={baud}:format=hex", "uart=rx-data")
    return [int(g, 16) for g in got], "sigrok"
