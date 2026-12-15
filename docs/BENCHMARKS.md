# What does the bit pipe buy us?

The bit pipe is intended to reduce the amount of work firmware does between bits. To make that claim measurable, the first benchmark compares two ways of implementing NRZI on the same Rosetta engine.

Run from the repository root:

```sh
python tools/benchmark.py
PYTHONPATH=tools python -m pytest test/unit/test_benchmark.py -q
```

## NRZI microbenchmark

The initial state, input bits and output rule are identical. A zero toggles the output; a one leaves it unchanged.

| Kernel | Static instruction words | Expected executed ticks per bit |
|---|---:|---:|
| Programmable LUT bit pipe | 1 | 1 |
| Software-only Rosetta implementation | 5 | 4 |

The software baseline shifts a bit, branches, conditionally toggles the saved state and writes the output. Its two paths are balanced. The bit-pipe kernel shifts one bit and updates a registered LUT in the same instruction.

The script assembles both kernels, steps the cycle-accurate model, checks every output against a separate reference encoder and reports actual loop cycle counts. Tests cover all zeros, all ones, alternating and mixed patterns. The table above is derived from instruction paths; model/CI execution is pending verification on the new commit.

This is a narrow comparison of two Rosetta kernels, not a speed claim against a real RP2040 or other PIO device. It excludes FIFO refills, initialization, CRC, stuffing, framing, host SPI and clock constraints. Other firmware or a differently optimized PIO implementation may perform differently.

## Firmware footprint

The same script prints assembled word counts and bank requirements for the demonstrated protocol programs. The frozen chip has two banks of 32 words. Some larger programs use both banks, so two simultaneous arbitrary protocols are not guaranteed.

## Next measurements

- RTL lockstep confirmation of the exact benchmark kernels.
- CRC and run-length software-vs-pipe comparisons with identical data.
- Full packet throughput with host overhead included.
- A separately implemented RP2040 PIO baseline; report clock and instruction memory differences explicitly.
- Actual logic-analyzer measurements on FPGA or fabricated hardware.

Do not turn any model-only number into a hardware measurement.
