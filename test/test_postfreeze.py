# SPDX-FileCopyrightText: © 2026 Arya Upadhyay
# SPDX-License-Identifier: Apache-2.0
"""Protocols added after the RTL freeze (git tag rtl-freeze): firmware and
configuration only. Each runs on the full chip against an emulated device,
with sigrok as an independent decoder."""
import os

import cocotb
from cocotb.triggers import ClockCycles, FallingEdge, ReadOnly

from chip import Chip, GLOBAL, have_sigrok, sigrok, write_vcd
from rosetta.model import Config

FW = os.path.join(os.path.dirname(__file__), "../firmware")
CLK_PER_US = 48


def fw(name):
    return open(os.path.join(FW, name)).read()


# ------------------------------------------------------------------ WS2812
@cocotb.test()
async def test_ws2812(dut):
    DIN = 13
    chip = Chip(dut)
    await chip.reset()
    prog = await chip.load(0, fw("ws2812.ros"))
    await chip.configure(0, prog, Config(set_base=DIN, set_count=1, out_right=0), pin_mask=1 << DIN)
    leds = [0x00FF0000, 0x0000FF00, 0x000000FF, 0x00123456]       # GRB words
    await chip.push_words(0, leds[:2])
    chip.start_capture()
    await chip.start(0x1)
    await chip.push_words(0, leds[2:])
    await ClockCycles(dut.clk, 4 * 24 * 60 + 60 * CLK_PER_US)       # + >50 us latch
    chip.stop_capture()
    din = chip.pin_trace(DIN)
    # Exact pulse widths: every high pulse is 19 (a 0) or 38 (a 1) clocks.
    highs, run = [], 0
    for v in din:
        if v:
            run += 1
        elif run:
            highs.append(run)
            run = 0
    assert set(highs) <= {19, 38}, f"high pulse widths {sorted(set(highs))}"
    bits = [int(h == 38) for h in highs]
    words = [int("".join(map(str, bits[i:i + 24])), 2) for i in range(0, len(bits), 24)]
    assert words == leds, f"decoded {[hex(w) for w in words]}"
    if have_sigrok():
        write_vcd("ws2812.vcd", {"DIN": din})
        ann = sigrok("ws2812.vcd", "rgb_led_ws281x:din=DIN", "rgb_led_ws281x=rgb")
        dut._log.info("sigrok ws281x: " + " | ".join(ann))
        assert len(ann) == len(leds), f"sigrok saw {len(ann)} LEDs: {ann}"


# ------------------------------------------------------------------ 1-Wire
def crc8_maxim(data):
    crc = 0
    for b in data:
        for _ in range(8):
            mix = (crc ^ b) & 1
            crc >>= 1
            if mix:
                crc ^= 0x8C
            b >>= 1
    return crc


class OneWireSlave:
    """Emulated 1-Wire device: presence after reset; READ ROM (0x33) returns
    its 64-bit ROM code. Works in clock cycles."""

    def __init__(self, rom):
        self.rom_bits = [(rom[i // 8] >> (i % 8)) & 1 for i in range(64)]
        self.t = 0
        self.low_since = None
        self.pull_until = -1
        self.pull_from = -1
        self.mode, self.rx, self.nbits, self.txi = "idle", 0, 0, 0
        self.sample_at = None
        self.log = []

    def step(self, master_low):
        t = self.t
        slave_low = self.pull_from <= t < self.pull_until
        line = 0 if (master_low or slave_low) else 1
        if master_low and self.low_since is None:          # falling edge from the master
            self.low_since = t
            if self.mode == "rx":
                self.sample_at = t + 30 * CLK_PER_US
            elif self.mode == "tx":
                if not self.rom_bits[self.txi]:
                    self.pull_from, self.pull_until = t, t + 45 * CLK_PER_US
                self.txi += 1
                if self.txi == 64:
                    self.mode = "idle"
        if not master_low and self.low_since is not None:   # master released
            if t - self.low_since >= 400 * CLK_PER_US:       # reset pulse
                self.pull_from, self.pull_until = t + 30 * CLK_PER_US, t + 150 * CLK_PER_US
                self.mode, self.rx, self.nbits = "rx", 0, 0
                self.log.append("reset")
            self.low_since = None
        if self.sample_at is not None and t == self.sample_at:
            self.rx |= line << self.nbits
            self.nbits += 1
            self.sample_at = None
            if self.nbits == 8:
                self.log.append(f"cmd {self.rx:#04x}")
                self.mode, self.txi = ("tx", 0) if self.rx == 0x33 else ("idle", 0)
        self.t += 1
        return line


@cocotb.test()
async def test_onewire_read_rom(dut):
    DQ = 0
    rom = [0x28, 0xAA, 0x5C, 0x12, 0x09, 0x00, 0x00]
    rom.append(crc8_maxim(rom))
    chip = Chip(dut)
    await chip.reset()
    prog = await chip.load(0, fw("onewire.ros"))
    await chip.configure(0, prog, Config(set_base=DQ, set_count=1, in_base=DQ, out_right=1,
                                         in_right=1, div=CLK_PER_US - 1), pin_mask=1 << DQ)
    await chip.write(GLOBAL + 0x05, [1 << DQ])               # open-drain
    slave = OneWireSlave(rom)
    trace = []

    async def bus():
        # one step per clock: outputs only change on rising edges, so the
        # falling edge can both read them and drive the line
        while True:
            await FallingEdge(dut.clk)
            out, oe = int(dut.uio_out.value), int(dut.uio_oe.value)
            line = slave.step(bool((oe >> DQ) & 1) and not (out >> DQ) & 1)
            dut.uio_in.value = line << DQ
            trace.append(line)

    task = cocotb.start_soon(bus())
    await chip.start(0x1)
    words = [0x100 | 0x33] + [0xFF] * 8                    # reset + READ ROM, then read 8 bytes
    got = []
    for w in words:
        await chip.push_words(0, [w])
        got += await chip.pop_available(0)
    got += await chip.pop_words(0, 10 - len(got), timeout_clocks=10 ** 7)
    task.cancel()
    presence, echo, rom_read = got[0] >> 31, got[1] & 0xFF, [g & 0xFF for g in got[2:]]
    assert presence == 0, "no presence pulse seen"
    assert echo == 0x33 and slave.log[:2] == ["reset", "cmd 0x33"], f"slave saw {slave.log}"
    assert rom_read == rom, f"read ROM {[hex(b) for b in rom_read]}"
    assert crc8_maxim(rom_read[:7]) == rom_read[7], "ROM CRC-8 mismatch"
    if have_sigrok():
        write_vcd("onewire.vcd", {"OWR": trace[::12]}, ps=12 * 20834)
        ann = sigrok("onewire.vcd", "onewire_link:owr=OWR,onewire_network", "onewire_network=text")
        dut._log.info("sigrok onewire: " + " | ".join(ann))
        assert any("Read ROM" in a for a in ann), f"sigrok: {ann}"
        assert any(f"{int.from_bytes(bytes(rom), 'little'):016x}" in a.lower() for a in ann), f"sigrok: {ann}"


# ------------------------------------------------------------------ JTAG
TAP_NEXT = {  # IEEE 1149.1 TAP controller: state -> (next if TMS=0, next if TMS=1)
    "TLR": ("RTI", "TLR"), "RTI": ("RTI", "SELDR"), "SELDR": ("CAPDR", "SELIR"),
    "CAPDR": ("SHDR", "EX1DR"), "SHDR": ("SHDR", "EX1DR"), "EX1DR": ("PADR", "UPDR"),
    "PADR": ("PADR", "EX2DR"), "EX2DR": ("SHDR", "UPDR"), "UPDR": ("RTI", "SELDR"),
    "SELIR": ("CAPIR", "TLR"), "CAPIR": ("SHIR", "EX1IR"), "SHIR": ("SHIR", "EX1IR"),
    "EX1IR": ("PAIR", "UPIR"), "PAIR": ("PAIR", "EX2IR"), "EX2IR": ("SHIR", "UPIR"),
    "UPIR": ("RTI", "SELDR"),
}


class TapSlave:
    """Emulated JTAG TAP with a 4-bit IR; IDCODE (0b0001) is selected after reset."""

    def __init__(self, idcode):
        self.idcode, self.state, self.ir, self.dr, self.tdo = idcode, "TLR", 1, 0, 0
        self.prev_tck = 0
        self.states = []

    def step(self, tck, tms, tdi):
        if tck and not self.prev_tck:                       # rising edge: shift, then move
            if self.state == "CAPDR":
                self.dr = self.idcode if self.ir == 1 else 0
            elif self.state == "SHDR":
                self.dr = (self.dr >> 1) | (tdi << 31)
            elif self.state == "UPIR":
                pass
            nxt = TAP_NEXT[self.state][tms]
            if nxt == "TLR":
                self.ir = 1
            self.state = nxt
            self.states.append(nxt)
        if not tck and self.prev_tck and self.state == "SHDR":   # falling edge: TDO update
            self.tdo = self.dr & 1
        self.prev_tck = tck
        return self.tdo


@cocotb.test()
async def test_jtag_idcode(dut):
    TDI, TMS, TCK, TDO = 13, 14, 15, 8
    idcode = 0x4BA00477                                  # an ARM-style IDCODE (bit 0 = 1)
    chip = Chip(dut)
    await chip.reset()
    prog = await chip.load(0, fw("jtag.ros"))
    await chip.configure(0, prog, Config(out_base=TDI, out_count=2, side_base=TCK, in_base=TDO,
                                         out_right=1, in_right=1, autopull=1, pull_thresh=0,
                                         autopush=1, push_thresh=16, div=3),
                         pin_mask=(1 << TDI) | (1 << TMS) | (1 << TCK))
    tms = [1] * 5 + [0, 1, 0, 0] + [0] * 31 + [1, 1, 0]   # reset, RTI, SelDR, CapDR, ShDR x32, Upd, RTI
    n = len(tms)
    pairs = [(t << 1) for t in tms] + [0] * (-n % 16)
    words = [n] + [sum(p << (2 * i) for i, p in enumerate(pairs[j:j + 16])) for j in range(0, len(pairs), 16)]
    tap = TapSlave(idcode)
    trace = {"TCK": [], "TMS": [], "TDI": [], "TDO": []}

    async def bus():
        while True:
            await FallingEdge(dut.clk)
            uo = int(dut.uo_out.value)
            tck, tms_, tdi = (uo >> (TCK - 11)) & 1, (uo >> (TMS - 11)) & 1, (uo >> (TDI - 11)) & 1
            tdo = tap.step(tck, tms_, tdi)
            chip.set_inputs(0b11110 | tdo)
            for k, v in (("TCK", tck), ("TMS", tms_), ("TDI", tdi), ("TDO", tdo)):
                trace[k].append(v)

    task = cocotb.start_soon(bus())
    await chip.push_words(0, words[:2])
    await chip.start(0x1)
    await chip.push_words(0, words[2:])
    rx = await chip.pop_words(0, n // 16 + 1, timeout_clocks=10 ** 6)
    task.cancel()
    tdo_bits = []
    for i, w in enumerate(rx):
        k = 16 if i < n // 16 else n % 16
        tdo_bits += [(w >> (32 - k + b)) & 1 for b in range(k)]
    captured = sum(b << i for i, b in enumerate(tdo_bits[9:41]))   # the 32 Shift-DR cycles
    assert tap.states[-3:] == ["EX1DR", "UPDR", "RTI"], f"TAP path {tap.states}"
    assert captured == idcode, f"IDCODE read {captured:#010x}"
    if have_sigrok():
        write_vcd("jtag.vcd", trace)
        ann = sigrok("jtag.vcd", "jtag:tdi=TDI:tdo=TDO:tck=TCK:tms=TMS", "jtag=bitstring-tdo")
        dut._log.info("sigrok jtag: " + " | ".join(ann))
        assert any(f"{idcode:08x}" in a.lower() or f"{idcode:032b}" in a for a in ann), f"sigrok: {ann}"
