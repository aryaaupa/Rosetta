"""Mutation testing: plant known bugs in the RTL and check the test suite
catches every one. A mutant that survives means a hole in the tests.
Usage: python3 mutation_test.py   (from test/engine)"""
import os
import shutil
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET
from collections import namedtuple
from pathlib import Path

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.join(HERE, "../../src")

MUTANTS = [
    ("deadline off by one", "rosetta_engine.v",
     "end else if (now1 != dl) begin", "end else if (now != dl) begin"),
    ("x-- does not decrement", "rosetta_engine.v",
     "if (a[10:7] == 4'd2) n_x = x - 16'd1;", "if (a[10:7] == 4'd2) n_x = x;"),
    ("out shifts the wrong end", "rosetta_engine.v",
     "wire [31:0] out_v   = cfg_out_right ? (osr_src_w & m_n) : rs_out;",
     "wire [31:0] out_v   = cfg_out_right ? ((osr_src_w >> 1) & m_n) : rs_out;"),
    ("rising/falling edge swapped", "rosetta_engine.v",
     "3'd4: cnd = a[10] ? (!pprev && pbit) : (pprev && !pbit);",
     "3'd4: cnd = a[10] ? (pprev && !pbit) : (!pprev && pbit);"),
    ("side-set loses to instruction", "rosetta_engine.v",
     "n_odr = ((n_odr & ~side_mask)", "n_odr = ((pins_out & ~side_mask)"),
    ("late flag never set", "rosetta_engine.v",
     "if (dd[15]) begin n_late = 1'b1; ph_t = 1'b1; end",
     "if (dd[15]) begin n_late = 1'b0; ph_t = 1'b1; end"),
    ("wrap ignored", "rosetta_engine.v",
     "else if (pc == cfg_wrap_top) n_pc = cfg_wrap_bottom;", "else if (1'b0) n_pc = cfg_wrap_bottom;"),
    ("timeout does not decrement Y", "rosetta_engine.v",
     "else if (a[6]) begin  n_y = y - 16'd1; complete = 1'b0; end",
     "else if (a[6]) begin  complete = 1'b0; end"),
    ("FIFO accepts push when full", "rosetta_fifo.v",
     "wire do_push = push && !full;", "wire do_push = push;"),
    ("alu subtract adds instead", "rosetta_engine.v",
     "wire        alu_sub = (a[10:8] == 3'd7);", "wire        alu_sub = 1'b0;"),
    ("delay field ignored", "rosetta_engine.v",
     "n_dcnt  = delay;", "n_dcnt  = 5'd0;"),
    ("CRC feedback ignores input bit", "rosetta_engine.v",
     "((crc_msb ^ r_bit) ? cfg_crc_poly : 16'd0)", "(crc_msb ? cfg_crc_poly : 16'd0)"),
    ("run unit never restarts", "rosetta_engine.v",
     "if (run_c == cfg_run_n) begin n_runhit = 1'b1; n_run = 4'd0; end",
     "if (run_c == cfg_run_n) begin n_runhit = 1'b1; n_run = run_c; end"),
    ("cell 1+ loses its combinational view of cell 0", "rosetta_engine.v",
     "if (ck > 0) begin : g_c0c assign c0v = cell_o[0];", "if (ck > 0) begin : g_c0c assign c0v = q[0];"),
    ("cell clock-enable ignored", "rosetta_engine.v",
     "if (!cfg_cell_ce[ci] || strobe) n_q[ci] = cell_f[ci];", "n_q[ci] = cell_f[ci];"),
    ("pin override 0 wins over 1", "rosetta_engine.v",
     "assign pins_out  = ((po0 & ~ov1m) | (q[cfg_ovr1[6:5]] ? ov1m : 32'd0)) & PIN_MASK;",
     "assign pins_out  = po0 & PIN_MASK;"),
]

MODULES = ("test_uart_tx", "test_edges", "test_random")
Outcome = namedtuple("Outcome", "tests failures")


def read_results(path, returncode, module):
    """Only executed assertion failures count as evidence that a mutant died."""
    cases = ET.parse(path).findall(".//testcase")
    if not cases:
        raise RuntimeError("simulation produced no test cases")
    tests, failures = set(), set()
    for case in cases:
        name = case.get("name")
        if case.get("classname") != module or not name or name in tests:
            raise RuntimeError("simulation produced missing or unexpected test identities")
        tests.add(name)
        if case.find("skipped") is not None or case.find("error") is not None:
            raise RuntimeError(f"{name}: test skipped or failed to execute")
        failure = case.find("failure")
        if failure is not None:
            if failure.get("type") != "AssertionError":
                raise RuntimeError(f"{name}: non-assertion failure: {failure.get('type')}")
            failures.add(name)
    if returncode and not failures:
        raise RuntimeError(f"make exited {returncode} without a recorded test assertion")
    return Outcome(frozenset(tests), frozenset(failures))


def run_module(src, module, work, env):
    work = Path(work)
    work.mkdir(parents=True, exist_ok=True)
    results = work / "results.xml"
    results.unlink(missing_ok=True)  # Never reuse a previous simulation's report.
    run = subprocess.run(
        ["make", "-s", "-B", f"SRC_DIR={src}", f"COCOTB_TEST_MODULES={module}",
         f"SIM_BUILD={work / 'build'}", f"COCOTB_RESULTS_FILE={results}"],
        cwd=HERE, env=env, capture_output=True, text=True,
    )
    try:
        return read_results(results, run.returncode, module)
    except (OSError, ET.ParseError, RuntimeError) as exc:
        detail = (run.stdout + run.stderr)[-4000:]
        raise RuntimeError(f"{module}: verification infrastructure failed: {exc}\n{detail}") from exc


def main():
    env = dict(os.environ, RANDOM_SEEDS="40", RANDOM_CYCLES="600")
    survivors = 0
    with tempfile.TemporaryDirectory(prefix="rosetta-mutations-") as directory:
        root = Path(directory)
        baseline = {}
        for module in MODULES:
            result = run_module(SRC, module, root / "baseline" / module, env)
            if result.failures:
                raise RuntimeError(f"unmodified RTL failed {module}; mutation scores are invalid")
            baseline[module] = result.tests
        print("Unmodified RTL baseline passed all mutation test modules", flush=True)
        for number, (name, fname, old, new) in enumerate(MUTANTS):
            src = root / str(number) / "src"
            shutil.copytree(SRC, src)
            path = src / fname
            text = path.read_text()
            if text.count(old) != 1:
                raise RuntimeError(f"mutant '{name}': pattern not found exactly once")
            path.write_text(text.replace(old, new))
            caught = []
            for module in MODULES:
                result = run_module(src, module, root / str(number) / module, env)
                if result.tests != baseline[module]:
                    raise RuntimeError(f"{name}: {module} did not run the baseline test set")
                if result.failures:
                    caught.append(module)
            status = "caught by " + ", ".join(caught) if caught else "SURVIVED"
            survivors += not caught
            print(f"{name:34s} {status}", flush=True)
    print(f"{len(MUTANTS) - survivors}/{len(MUTANTS)} mutants caught")
    return 1 if survivors else 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (OSError, RuntimeError) as exc:
        print(f"mutation testing aborted: {exc}", file=sys.stderr)
        sys.exit(2)
