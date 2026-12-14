# SPDX-FileCopyrightText: © 2026 Arya Upadhyay
# SPDX-License-Identifier: Apache-2.0
"""Protocol firmware on the full chip, against emulated devices.

Each test has two independent oracles:
  1. the emulated device's own view (what the slave received / what the
     chip's RX FIFO returned), and
  2. sigrok's protocol decoder run over the recorded bus waveform.
Only top-level pins are used, so the tests also run at gate level."""
import os

import cocotb
from cocotb.triggers import ClockCycles, FallingEdge, ReadOnly

from chip import Chip, GLOBAL, have_sigrok, sigrok, write_vcd
from rosetta.model import Config

FW = os.path.join(os.path.dirname(__file__), "../firmware")


def fw(name):
    return open(os.path.join(FW, name)).read()


# ------------------------------------------------------------------ UART RX
@cocotb.test()
async def test_uart_rx(dut):
    """Bytes sent into P8 with +2% and -2% baud error, plus one frame with
    a bad stop bit that must be dropped."""
    chip = Chip(dut)
    await chip.reset()
    bit = 48                                  # 1 Mbaud at 48 MHz
    prog = await chip.load(0, fw("uart_rx.ros"))
    await chip.configure(0, prog, Config(in_base=8, jmp_pin=8, in_right=1), pin_mask=0)
    chip.set_inputs(0b11111)                  # idle high
    await chip.push(0, bit)
    await chip.start(0x1)
    await ClockCycles(dut.clk, 50)

    frames = [(0x5A, True, 1.02), (0xC3, True, 0.98), (0x77, False, 1.0),
              (0x01, True, 1.0), (0xFE, True, 1.02)]

    async def sender():
        for byte, stop_ok, skew in frames:
            t = bit * skew
            levels = [0] + [(byte >> k) & 1 for k in range(8)] + [int(stop_ok)]
            acc = 0.0
            for lv in levels:
                chip.set_inputs(0b11110 | lv)
                acc += t
                n = int(round(acc))
                acc -= n
                await ClockCycles(dut.clk, n)
            chip.set_inputs(0b11111)
            await ClockCycles(dut.clk, 12 * bit)     # idle gap lets the host drain the FIFO

    task = cocotb.start_soon(sender())
    expected = [b for b, ok, _ in frames if ok]
    got = await chip.pop_words(0, len(expected))
    await task
    await ClockCycles(dut.clk, 4 * bit)
    _, rx_left = await chip.counts(0)
    assert got == expected, f"received {[hex(g) for g in got]}, expected {[hex(e) for e in expected]}"
    assert rx_left == 0, "framing-error frame was not dropped"
    dut._log.info(f"UART RX: {len(got)} bytes at +/-2% baud error, bad frame dropped")


# ------------------------------------------------------------------ SPI master
@cocotb.test()
async def test_spi_master_mode0(dut):
    CS, SCK, MOSI, MISO = 13, 14, 15, 8
    chip = Chip(dut)
    await chip.reset()
    prog = await chip.load(0, fw("spi_master.ros"))
    await chip.configure(0, prog, Config(set_base=CS, set_count=1, out_base=MOSI, out_count=1,
                                         side_base=SCK, in_base=MISO, out_right=0, in_right=0,
                                         div=3), pin_mask=(1 << CS) | (1 << SCK) | (1 << MOSI))
    sent = [0xA5, 0x3C, 0x00, 0xFF]
    reply = [0x81, 0x7E, 0xC9, 0x12]
    # Emulated mode-0 slave: MISO changes on SCK falling edges (and on CS low).
    trace = {"CS": [], "SCK": [], "MOSI": [], "MISO": []}
    # byte index = number of CS_n falling edges seen so far - 1. (CS_n is low
    # before the firmware first drives it high: output pins reset low.)
    seen_mosi, state = [], {"byte": -1, "bit": 0, "miso": 1, "rx": 0}

    async def slave():
        prev_cs, prev_sck = 0, 0          # outputs reset low, so CS_n starts low
        while True:
            await FallingEdge(dut.clk)
            await ReadOnly()
            uo = int(dut.uo_out.value)
            cs, sck, mosi = (uo >> (CS - 11)) & 1, (uo >> (SCK - 11)) & 1, (uo >> (MOSI - 11)) & 1
            await FallingEdge(dut.clk)    # leave read-only phase before driving
            if prev_cs and not cs:
                state["byte"] = min(state["byte"] + 1, len(reply) - 1)
                state["bit"], state["rx"] = 0, 0
                state["miso"] = (reply[state["byte"]] >> 7) & 1
            if not cs and sck and not prev_sck:          # rising: sample MOSI
                state["rx"] = (state["rx"] << 1) | mosi
                state["bit"] += 1
                if state["bit"] == 8:
                    seen_mosi.append(state["rx"])
            if not cs and prev_sck and not sck and state["bit"] < 8:   # falling: next MISO bit
                state["miso"] = (reply[state["byte"]] >> (7 - state["bit"])) & 1
            chip.set_inputs(0b11110 | state["miso"])
            for k, v in (("CS", cs), ("SCK", sck), ("MOSI", mosi), ("MISO", state["miso"])):
                trace[k].append(v)
            prev_cs, prev_sck = cs, sck

    task = cocotb.start_soon(slave())
    await chip.push_words(0, sent[:2])
    await chip.start(0x1)
    got = []
    for b in sent[2:]:
        await chip.push_words(0, [b])
        got += await chip.pop_available(0)
    got += await chip.pop_words(0, len(reply) - len(got))
    await ClockCycles(dut.clk, 400)
    task.cancel()
    assert seen_mosi == sent, f"slave saw MOSI {[hex(x) for x in seen_mosi]}"
    assert got == reply, f"chip read MISO {[hex(x) for x in got]}"
    if have_sigrok():
        write_vcd("spi.vcd", trace)
        dec = "spi:clk=SCK:mosi=MOSI:miso=MISO:cs=CS:cpol=0:cpha=0"
        mosi = [int(x, 16) for x in sigrok("spi.vcd", dec, "spi=mosi-data")]
        miso = [int(x, 16) for x in sigrok("spi.vcd", dec, "spi=miso-data")]
        assert mosi == sent and miso == reply, f"sigrok: mosi {mosi} miso {miso}"
    dut._log.info("SPI mode 0: slave and sigrok agree on both directions")


# ------------------------------------------------------------------ I2C master
class I2CSlave:
    """Open-drain bus + emulated I2C slave at address `addr` that ACKs its
    own address and every data byte, NACKs other addresses, and stretches
    SCL for `stretch` clocks after each ACK."""

    def __init__(self, addr, stretch):
        self.addr, self.stretch = addr, stretch
        self.state, self.bits, self.shift = "idle", 0, 0
        self.drive_sda, self.hold_scl, self.acking = 0, 0, False
        self.addressed = False
        self.log = []                         # (kind, byte)
        self.prev = (1, 1)

    def step(self, m_sda, m_scl):
        """m_* = 1 if the master releases the line. Returns bus (sda, scl)."""
        scl = int(m_scl and self.hold_scl == 0)
        sda = int(m_sda and not self.drive_sda)
        psda, pscl = self.prev
        if self.hold_scl:
            self.hold_scl -= 1
        if pscl and scl and psda and not sda:
            self.state, self.bits, self.shift = "addr", 0, 0
            self.log.append(("start", None))
        elif pscl and scl and not psda and sda:
            self.state = "idle"
            self.log.append(("stop", None))
        elif scl and not pscl and self.state != "idle" and self.bits < 8:
            self.shift = (self.shift << 1) | sda
            self.bits += 1
        elif pscl and not scl and self.state != "idle":
            if self.bits == 8 and not self.acking:
                if self.state == "addr":
                    self.addressed = (self.shift >> 1) == self.addr
                    self.log.append(("addr", self.shift))
                    ack = self.addressed
                else:
                    self.log.append(("data", self.shift))
                    ack = self.addressed
                self.acking, self.drive_sda = ack, int(ack)
                if not ack:
                    self.bits = 9
            elif self.bits == 8 and self.acking:
                self.acking, self.drive_sda = False, 0
                self.bits, self.shift, self.state = 0, 0, "data"
                self.hold_scl = self.stretch
            elif self.bits == 9:
                self.bits, self.shift, self.state = 0, 0, "data"
        self.prev = (sda, scl)
        return sda, scl


@cocotb.test()
async def test_i2c_master_with_stretching_and_nack(dut):
    SDA, SCL = 0, 1
    chip = Chip(dut)
    await chip.reset()
    prog = await chip.load(0, fw("i2c_master.ros"))
    await chip.configure(0, prog, Config(set_base=SDA, set_count=2, out_base=SDA, out_count=1,
                                         side_base=SCL, in_base=SDA, out_right=1, in_right=0,
                                         div=6), pin_mask=(1 << SDA) | (1 << SCL))
    await chip.write(GLOBAL + 0x05, [0b11])            # open-drain on P0, P1
    START, STOP = 1 << 8, 1 << 9
    words = [0xA0 | START, 0x12, 0x34 | STOP, 0xB0 | START | STOP]   # 0x50 write; 0x58 absent
    slave = I2CSlave(addr=0x50, stretch=60)
    trace = {"SDA": [], "SCL": []}

    async def bus():
        while True:
            await FallingEdge(dut.clk)
            await ReadOnly()
            out, oe = int(dut.uio_out.value), int(dut.uio_oe.value)
            await FallingEdge(dut.clk)
            m_sda = 0 if (oe >> SDA) & 1 and not (out >> SDA) & 1 else 1
            m_scl = 0 if (oe >> SCL) & 1 and not (out >> SCL) & 1 else 1
            sda, scl = slave.step(m_sda, m_scl)
            dut.uio_in.value = (sda << SDA) | (scl << SCL)
            trace["SDA"].append(sda)
            trace["SCL"].append(scl)

    task = cocotb.start_soon(bus())
    await chip.push_words(0, words[:2])
    await chip.start(0x1)
    acks = []
    for w in words[2:]:
        await chip.push_words(0, [w])
        acks += [a & 1 for a in await chip.pop_available(0)]
    acks += [a & 1 for a in await chip.pop_words(0, len(words) - len(acks))]
    await ClockCycles(dut.clk, 3000)
    task.cancel()
    assert acks == [0, 0, 0, 1], f"ACK bits {acks}: expected ACK, ACK, ACK, NACK"
    kinds = [k for k, _ in slave.log]
    data = [b for k, b in slave.log if b is not None]
    assert data == [0xA0, 0x12, 0x34, 0xB0], f"slave saw {[hex(b) for b in data]}"
    assert kinds.count("start") == 2 and kinds.count("stop") == 2, f"bus conditions {kinds}"
    if have_sigrok():
        write_vcd("i2c.vcd", trace)
        dec = "i2c:scl=SCL:sda=SDA"
        aw = sigrok("i2c.vcd", dec, "i2c=address-write")
        dw = sigrok("i2c.vcd", dec, "i2c=data-write")
        nk = sigrok("i2c.vcd", dec, "i2c=nack")
        dut._log.info(f"sigrok: address-write {aw}, data-write {dw}, nack {nk}")
        aw = [a.split(":")[-1].strip().upper() for a in aw if a.startswith("Address write")]
        dw = [d.split(":")[-1].strip().upper() for d in dw if d.startswith("Data write")]
        assert aw == ["50", "58"], f"sigrok addresses {aw}"
        assert dw == ["12", "34"], f"sigrok data {dw}"
        assert len(nk) == 1, f"sigrok NACKs {nk}"
    dut._log.info("I2C: start/stop, ACK/NACK and clock stretching verified")
