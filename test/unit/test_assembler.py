"""Firmware input errors must not silently become different machine programs."""
import os
from pathlib import Path
import subprocess
import sys

import pytest

from rosetta.asm import AsmError, assemble

ROOT = Path(__file__).resolve().parents[2]


@pytest.mark.parametrize("source", [
    "", "; comments only", ".origin -1\nnop", ".origin 128\nnop",
    ".program", ".program a b", ".origin", ".origin bad\nnop",
    ".side_set", ".side_set bad\nnop", ".define X", ".define X bad\nnop",
    ".wrap extra\nnop", ".wrap_target extra\nnop",
    "nop ignored", "wait pin 0 ignored", "wait pin 0 1 timeout",
    "entry:\n.origin 32\njmp entry", "nop\n.origin 32",
    "nop\n.side_set 1", "nop\n.wrap_target", "nop\n.wrap\n.wrap_target\nnop",
])
def test_invalid_programs_raise_assembler_errors(source):
    with pytest.raises(AsmError):
        assemble(source)


@pytest.mark.parametrize("origin", [-1, 128, 1.5, "32"])
def test_invalid_api_origins(origin):
    with pytest.raises(AsmError, match="origin"):
        assemble("nop", origin=origin)


def test_tabs_and_spaces_have_the_same_encoding():
    assert assemble("set\tx, 1\njmp\t0").words == assemble("set x, 1\njmp 0").words


def test_origin_override_and_labels_remain_consistent():
    p = assemble(".define BASE 64\n.origin BASE\nentry: nop\njmp entry", origin=32)
    assert p.origin == p.labels["entry"] == p.wrap_bottom == 64
    assert p.wrap_top == 65 and p.words[1] & 127 == 64


# Banks each program may occupy (chip: 3 banks of 32 words). Default 1.
BANK_BUDGET = {"usb_ls_tx.ros": 2, "can_tx.ros": 2}


@pytest.mark.parametrize("filename", sorted((ROOT / "firmware").glob("*.ros")))
@pytest.mark.parametrize("origin", [0, 32, 64])
def test_existing_firmware_fits_its_banks(filename, origin):
    banks = BANK_BUDGET.get(filename.name, 1)
    if origin + 32 * banks > 96:
        pytest.skip("program does not start in this bank")
    p = assemble(filename.read_text(), origin=origin)
    assert 0 < len(p.words) <= 32 * banks
    assert origin <= p.wrap_bottom <= p.wrap_top < origin + len(p.words)


@pytest.mark.parametrize("source,args,exitcode", [
    (".program", [], 1), (".origin bad\nnop", [], 1),
    ("nop", ["-D", "missing_equals"], 2),
    ("nop", ["-D", "X=not_an_int"], 2),
    ("set x, X", ["-D", "X=0x2A"], 0),
])
def test_cli_reports_errors_without_tracebacks(tmp_path, source, args, exitcode):
    path = tmp_path / "input.ros"
    path.write_text(source)
    env = dict(os.environ, PYTHONPATH=str(ROOT / "tools"))
    result = subprocess.run([sys.executable, "-m", "rosetta.asm", str(path), *args],
                            cwd=ROOT, env=env, capture_output=True, text=True)
    assert result.returncode == exitcode
    assert "Traceback" not in result.stderr
    if exitcode:
        assert result.stderr


def test_micropython_driver_matches_firmware():
    """tools/host/rosetta_mp.py embeds uart_tx.ros as machine code; keep them in sync."""
    import ast
    src = (ROOT / "tools/host/rosetta_mp.py").read_text()
    tree = ast.parse(src)
    words = next(ast.literal_eval(n.value) for n in tree.body
                 if isinstance(n, ast.Assign) and isinstance(n.targets[0], ast.Name)
                 and n.targets[0].id == "UART_TX")
    p = assemble((ROOT / "firmware/uart_tx.ros").read_text())
    assert words == p.words
    assert "wrap_bottom=%d, wrap_top=%d" % (p.wrap_bottom, p.wrap_top) in src
