# SPDX-FileCopyrightText: © 2026 Arya Upadhyay
# SPDX-License-Identifier: Apache-2.0
"""USB low-speed transmit, built from the generic bit pipe.

Nothing on the chip is USB-specific: NRZI, the D+/D- pair, SE0, bit
stuffing and CRC16 are LUT-cell truth tables, a run-length setting and a
CRC polynomial (bitpipe_usb_ls below). The oracle is sigrok's
usb_signalling + usb_packet decoder stack, which recovers SYNC, PID and
data and independently checks the CRC16."""
import os

import cocotb
from cocotb.triggers import ClockCycles

from chip import Chip, GLOBAL, have_sigrok, sigrok, write_vcd
from rosetta.model import Config

FW = os.path.join(os.path.dirname(__file__), "../firmware")
DP, DM = 13, 14
TICKS_PER_BIT = 32            # 1.5 Mb/s at 48 MHz


def lut(fn):
    """16-bit truth table from fn(s0, s1, s2, s3)."""
    return sum(fn(i & 1, (i >> 1) & 1, (i >> 2) & 1, (i >> 3) & 1) << i for i in range(16))


def sels(*s):
    return sum(v << (4 * j) for j, v in enumerate(s))


def bitpipe_usb_ls():
    TX, CELL0, FORCE0 = 0, 4, 14
    tt = [lut(lambda tx, q, _a, _b: q if tx else 1 - q),        # cell 0: NRZI state (0 = J)
          lut(lambda n, se0, _a, _b: int(n and not se0)),        # cell 1: D+ (high in K)
          lut(lambda n, se0, _a, _b: int(not n and not se0)),    # cell 2: D- (high in J)
          0]
    sel = [sels(TX, CELL0, 0, 0), sels(CELL0, FORCE0, 0, 0), sels(CELL0, FORCE0, 0, 0), 0]
    return dict(
        crc_poly=0x8005, crc_init=0xFFFF, crc_wm1=15, crc_feed=1,
        run_n=6, run_mode=1,
        cell_tt=sum(t << (16 * k) for k, t in enumerate(tt)),
        cell_sel=sum(v << (16 * k) for k, v in enumerate(sel)),
        cell_reg=0b0111, cell_ce=0b0001,
        ovr0=0x80 | (1 << 5) | DP, ovr1=0x80 | (2 << 5) | DM)


def packet_words(pid, data=b"", crc=False):
    words = [pid | (len(data) << 8) | (int(crc) << 16)]
    data = bytes(data) + b"\x00" * (-len(data) % 4)
    words += [int.from_bytes(data[i:i + 4], "little") for i in range(0, len(data), 4)]
    return words


@cocotb.test()
async def test_usb_low_speed_tx(dut):
    chip = Chip(dut)
    await chip.reset()
    prog = await chip.load(0, open(os.path.join(FW, "usb_ls_tx.ros")).read())
    assert len(prog.words) <= 64
    await chip.write(GLOBAL + 0x07, [0x20])          # banks 0 and 1 -> engine 0, bank 2 -> engine 2
    cfg = Config(out_right=1, in_right=0, autopull=1, pull_thresh=0, **bitpipe_usb_ls())
    await chip.configure(0, prog, cfg, pin_mask=(1 << DP) | (1 << DM))
    await chip.configure_pipe(0, cfg)

    payload = bytes([0xFF, 0xFF, 0x01, 0x80, 0xAA, 0x55, 0x12, 0x34])   # 0xFF 0xFF forces stuffing
    words = ([TICKS_PER_BIT] + packet_words(0xC3, payload, crc=True)    # DATA0 + CRC16
             + packet_words(0xD2))                                        # ACK
    # The engine waits (re-anchoring its deadlines) until a header arrives, and
    # the host keeps each packet's data queued ahead of the line.
    await chip.push_words(0, words[:1])
    chip.start_capture()
    await chip.start(0x1)
    await chip.push_words(0, words[1:])
    await ClockCycles(dut.clk, 160 * TICKS_PER_BIT)
    chip.stop_capture()

    st = await chip.status(0)
    assert st & 0xC2 == 0, f"engine status {st:#x}: halted, error or a missed deadline (LATE)"
    dp, dm = chip.pin_trace(DP), chip.pin_trace(DM)
    if not have_sigrok():
        dut._log.warning("sigrok-cli not installed: USB decode skipped")
        return
    write_vcd("usb.vcd", {"DP": dp, "DM": dm})
    dec = "usb_signalling:dp=DP:dm=DM:signalling=low-speed,usb_packet"
    ann = sigrok("usb.vcd", dec, "usb_packet=packet-data0:packet-ack:crc16-ok:crc16-err:data:sync-err:packet-invalid")
    dut._log.info("sigrok usb_packet: " + " | ".join(ann))
    text = " ".join(ann)
    assert "crc16-err" not in text.lower() and "CRC16 ERROR" not in text.upper(), f"CRC16 error: {ann}"
    assert not any("Invalid" in a for a in ann), f"glitch decoded as a packet: {ann}"
    assert any("DATA0 [ FF FF 01 80 AA 55 12 34 ]" in a for a in ann), f"DATA0 payload wrong: {ann}"
    assert any(a.strip() == "ACK" for a in ann), f"no ACK packet decoded: {ann}"
    assert any(a.startswith("CRC16") for a in ann), f"CRC16 not reported as correct: {ann}"
