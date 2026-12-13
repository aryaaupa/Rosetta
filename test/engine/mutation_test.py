"""Mutation testing: plant known bugs in the RTL and check the test suite
catches every one. A mutant that survives means a hole in the tests.
Usage: python3 mutation_test.py   (from test/engine)"""
import os
import shutil
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.join(HERE, "../../src")

MUTANTS = [
    ("deadline off by one", "rosetta_engine.v",
     "end else if (now1 != dl) begin", "end else if (now != dl) begin"),
    ("x-- does not decrement", "rosetta_engine.v",
     "if (a[10:7] == 4'd2) n_x = x - 16'd1;", "if (a[10:7] == 4'd2) n_x = x;"),
    ("out shifts the wrong end", "rosetta_engine.v",
     "v     = osr_src & nmask(n);", "v     = (osr_src >> 1) & nmask(n);"),
    ("rising/falling edge swapped", "rosetta_engine.v",
     "3'd4: cnd = a[10] ? (!pprev && pbit) : (pprev && !pbit);",
     "3'd4: cnd = a[10] ? (pprev && !pbit) : (!pprev && pbit);"),
    ("side-set loses to instruction", "rosetta_engine.v",
     "n_odr = win_write(n_odr, cfg_side_base,", "n_odr = win_write(pins_out, cfg_side_base,"),
    ("late flag never set", "rosetta_engine.v",
     "if (dd[15]) n_late = 1'b1;", "if (dd[15]) n_late = 1'b0;"),
    ("wrap ignored", "rosetta_engine.v",
     "else if (pc == cfg_wrap_top) n_pc = cfg_wrap_bottom;", "else if (1'b0) n_pc = cfg_wrap_bottom;"),
    ("timeout does not decrement Y", "rosetta_engine.v",
     "else if (a[6]) begin  n_y = y - 16'd1; complete = 1'b0; end",
     "else if (a[6]) begin  complete = 1'b0; end"),
    ("FIFO accepts push when full", "rosetta_fifo.v",
     "wire do_push = push && !full;", "wire do_push = push;"),
    ("delay field ignored", "rosetta_engine.v",
     "n_dcnt  = delay;", "n_dcnt  = 5'd0;"),
]

env = dict(os.environ, RANDOM_SEEDS="40", RANDOM_CYCLES="600")
survivors = 0
for name, fname, old, new in MUTANTS:
    tmp = tempfile.mkdtemp()
    for f in os.listdir(SRC):
        shutil.copy(os.path.join(SRC, f), tmp)
    path = os.path.join(tmp, fname)
    text = open(path).read()
    assert text.count(old) == 1, f"mutant '{name}': pattern not found exactly once"
    open(path, "w").write(text.replace(old, new))
    caught = []
    for mod in ("test_uart_tx", "test_edges", "test_random"):
        r = subprocess.run(["make", "-s", "-B", f"SRC_DIR={tmp}", f"COCOTB_TEST_MODULES={mod}",
                            f"SIM_BUILD=sim_build_mut"], cwd=HERE, env=env,
                           capture_output=True, text=True)
        if "FAIL=0" not in r.stdout:
            caught.append(mod)
    shutil.rmtree(tmp)
    status = "caught by " + ", ".join(caught) if caught else "SURVIVED"
    survivors += not caught
    print(f"{name:34s} {status}", flush=True)
shutil.rmtree(os.path.join(HERE, "sim_build_mut"), ignore_errors=True)
print(f"{len(MUTANTS) - survivors}/{len(MUTANTS)} mutants caught")
sys.exit(1 if survivors else 0)
