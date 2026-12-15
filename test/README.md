# Rosetta verification

Install Icarus Verilog and `sigrok-cli`, create a Python virtual environment,
and install the pinned requirements:

```sh
python -m pip install -r test/requirements.txt
```

Run the following from the repository root:

```sh
# Assembler/layout/CLI validation and mutation-runner failure handling
PYTHONPATH=tools python -m pytest test/unit -q

# Full chip: host SPI/registers, two concurrent UART transmitters,
# UART RX, SPI mode 0, I2C, USB LS TX, CAN TX, WS2812, 1-Wire and JTAG
make -C test
python -m cocotb_tools.check_results test/results.xml

# Engine: cycle-exact UART TX, input edges and random model/RTL lockstep
make -C test/engine
python -m cocotb_tools.check_results test/engine/results.xml

# RTL mutations (core and bit pipe), scored only after an unmodified baseline passes
python test/engine/mutation_test.py
```

Both Makefiles also work when invoked inside their own directories. Paths use
make's `CURDIR`, so `make -C` resolves the same sources and Python helpers.
The engine Makefile accepts `SRC_DIR` for mutation or alternative-source runs.

## Mutation scoring

Each module gets a fresh simulation directory and XML result. A mutant counts
as detected only when an executed test records an `AssertionError`, with the
same test identities as its passing baseline. Missing simulators, failed
compilation/imports/decoders, missing or malformed XML, skipped tests and
unexpected test sets abort the run with exit code 2. Exit code 1 means at least
one mutant survived; 0 means every mutant was caught. A failed tool command is
never evidence of a detected hardware bug.

## Waveforms and gate-level checks

The chip testbench writes `test/tb.fst`; the engine wrapper writes its own
waveforms under `test/engine`. Protocol tests also generate VCD files for
sigrok decoding. Generated simulation files are not source artifacts.

Gate-level tests require the hardened netlist at `test/gate_level_netlist.v`
and the appropriate `PDK_ROOT`/`PDK` cell models:

```sh
make -C test GATES=yes
python -m cocotb_tools.check_results test/results.xml
```

The GDS workflow supplies these separately. Passing RTL tests does not establish
layout completion or timing closure at any particular frequency.
