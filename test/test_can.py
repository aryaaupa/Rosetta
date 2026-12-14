# SPDX-FileCopyrightText: © 2026 Arya Upadhyay
# SPDX-License-Identifier: Apache-2.0
"""CAN 2.0A transmit from the generic bit pipe: CRC-15 and equal-bit
stuffing are configuration (bitpipe_can below), the frame fields come from
the host. Oracles: an independent Python CAN frame encoder (bit for bit,
stuffing and CRC included) and sigrok's can decoder."""
import os

import cocotb
from cocotb.triggers import ClockCycles

from chip import Chip, GLOBAL, have_sigrok, sigrok, write_vcd
from rosetta.model import Config

FW = os.path.join(os.path.dirname(__file__), "../firmware")
TX = 0                         # bidirectional pin: floats recessive until driven
TICKS_PER_BIT = 48            # 1 Mbit/s at 48 MHz


def bitpipe_can():
    return dict(crc_poly=0x4599, crc_init=0, crc_wm1=14, crc_feed=1,
                run_n=5, run_mode=2,
                cell_tt=0xAA, cell_sel=0x1,      # cell 0 = LAST (LUT3 identity of input 0, combinational)
                cell_reg=0, cell_ce=0)


def frame_fields(ident, data):
    bits = [0] + [(ident >> (10 - i)) & 1 for i in range(11)] + [0, 0, 0]   # SOF, ID, RTR, IDE, r0
    bits += [(len(data) >> (3 - i)) & 1 for i in range(4)]
    for b in data:
        bits += [(b >> (7 - i)) & 1 for i in range(8)]
    return bits


def reference_wire_bits(ident, data):
    """Independent encoder: CRC-15 (ISO 11898-1 pseudo-code) and stuffing."""
    field = frame_fields(ident, data)
    crc = 0
    for b in field:
        nxt = b ^ ((crc >> 14) & 1)
        crc = (crc << 1) & 0x7FFF
        if nxt:
            crc ^= 0x4599
    stuffed_region = field + [(crc >> (14 - i)) & 1 for i in range(15)]
    out, run, last = [], 0, None
    for b in stuffed_region:
        out.append(b)
        run = run + 1 if b == last else 1
        last = b
        if run == 5:
            out.append(1 - b)
            last, run = 1 - b, 1
    return out + [1] * 13          # CRC delim, ACK slot, ACK delim, EOF, intermission


def frame_words(ident, data):
    bits = frame_fields(ident, data)
    words = [len(bits)]
    padded = bits + [0] * (-len(bits) % 32)
    for i in range(0, len(padded), 32):
        words.append(int("".join(map(str, padded[i:i + 32])), 2))
    return words


@cocotb.test()
async def test_can_tx(dut):
    chip = Chip(dut)
    await chip.reset()
    prog = await chip.load(0, open(os.path.join(FW, "can_tx.ros")).read())
    await chip.write(GLOBAL + 0x07, [0x00])           # banks 0, 1 -> engine 0
    cfg = Config(set_base=TX, set_count=1, out_base=TX, out_count=1, out_right=0, in_right=0,
                 autopull=1, pull_thresh=0, **bitpipe_can())
    await chip.configure(0, prog, cfg, pin_mask=1 << TX)
    await chip.configure_pipe(0, cfg)
    frames = [(0x123, bytes([0x00, 0xFF, 0x55])),   # long runs force stuffing
              (0x7EF, b"")]                          # long recessive runs (0x7Fx is illegal in CAN)
    words = [TICKS_PER_BIT] + [w for f in frames for w in frame_words(*f)]
    await chip.push_words(0, words[:1])
    chip.start_capture()
    await chip.start(0x1)
    await chip.push_words(0, words[1:])
    await ClockCycles(dut.clk, 140 * TICKS_PER_BIT)
    chip.stop_capture()

    st = await chip.status(0)
    assert st & 0xC2 == 0, f"engine status {st:#x}: halted, error or missed deadline"
    tx = chip.pin_trace(TX)
    # Oracle 1: bit-exact comparison with the reference encoder, sampling mid-bit.
    first = tx.index(0)
    expected = [b for f in frames for b in reference_wire_bits(*f)]
    got, t = [], first + TICKS_PER_BIT // 2
    for f in frames:
        n = len(reference_wire_bits(*f))
        got += [tx[t + i * TICKS_PER_BIT] for i in range(n)]
        t += n * TICKS_PER_BIT
        while t < len(tx) and tx[t] == 1:             # skip idle to the next SOF
            t += 1
        t += TICKS_PER_BIT // 2 - 1
    write_vcd("can.vcd", {"CAN": tx})
    if got != expected:
        i = next(k for k in range(len(expected)) if k >= len(got) or got[k] != expected[k])
        raise AssertionError(f"wire bit {i} differs from the reference CAN encoder: "
                             f"got {got[max(0, i-6):i+6]} expected {expected[max(0, i-6):i+6]}")
    # Oracle 2: sigrok.
    if not have_sigrok():
        return
    dec = "can:can_rx=CAN:nominal_bitrate=1000000"
    ann = sigrok("can.vcd", dec, "can=id:data:crc-sequence:warnings:stuff-bit")
    dut._log.info("sigrok can: " + " | ".join(a for a in ann if not a.startswith("S")))
    warn = [a for a in ann if "warn" in a.lower() or "invalid" in a.lower() or "error" in a.lower()]
    ids = [a for a in ann if a.startswith("Identifier:")]
    assert any("291" in a or "0x123" in a for a in ids) and any("0x7ef" in a.lower() for a in ids), f"ids {ids}"
    assert not [w for w in warn if "ACK" not in w.upper()], f"sigrok warnings: {warn}"
