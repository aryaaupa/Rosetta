"""Model checks for the isolated NRZI benchmark and raw receive experiment."""
from pathlib import Path
import sys

import pytest
from rosetta.asm import assemble
from rosetta.model import Config, EngineHarness

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools"))
from benchmark import compare, lut, nrzi_reference


@pytest.mark.parametrize("bits", [
    [0] * 32, [1] * 32, [0, 1] * 16, [1, 0, 0, 1, 1, 0, 1, 0] * 4
])
def test_nrzi_kernel(bits):
    pipe, software = compare(bits)
    assert pipe["samples"] == software["samples"] == nrzi_reference(bits)
    assert pipe["words"] == 1
    assert software["words"] == 5
    assert pipe["cycles"] == [1] * len(bits)
    assert software["cycles"] == [4] * len(bits)


@pytest.mark.parametrize("pid", [0xD2, 0xC3, 0x69])
def test_raw_usb_nrzi_capture(pid):
    path = ROOT / "firmware" / "experiments" / "usb_ls_raw_rx.ros"
    program = assemble(path.read_text())
    assert len(program.words) <= 32
    # Cell 0: current synchronized D+ XNOR cell 1's previous sampled state.
    # Cell 1: register synchronized D+ on the input strobe.
    cfg = Config(in_base=8, in_right=1, autopush=1, push_thresh=8,
                 cell_tt=lut(lambda p, q, _: p == q) |
                         (lut(lambda p, _q, _r: p) << 8),
                 cell_sel=3 | (5 << 3) | (3 << 9),
                 cell_reg=2, cell_ce=2)
    h = EngineHarness(cfg, program)
    bits = [0] * 7 + [1] + [(pid >> k) & 1 for k in range(8)]
    levels = [0] * 12
    for level in nrzi_reference(bits):
        levels.extend([level] * 22)
    levels.extend([levels[-1]] * 30)
    for level in levels:
        h.clock(level << 8)
        assert not (h.eng.err or h.eng.halt or h.eng.late)
    assert [word >> 24 for word in h.rx.q] == [0x80, pid]
