# Rosetta

A programmable protocol emulator ASIC for the [Jane Street × Tiny Tapeout competition](https://blog.janestreet.com/protocol-emulator-asic-competition/).

The idea behind Rosetta is to use the same hardware for different communication protocols. Instead of building a separate UART, SPI or CAN controller, I wanted to be able to load a small program and configure how the chip handles timing, encoding and error checks.

Rosetta has two independent I/O engines, 19 protocol pins and an SPI interface for loading programs from a host microcontroller. Each engine has a programmable CRC/LFSR, a run-length counter and four LUT3 cells.

## What works so far

These protocols have been tested in simulation:

- UART (TX and RX), SPI (master) and I2C (master)
- USB low-speed (TX) and CAN 2.0A (TX)
- WS2812, 1-Wire and JTAG (added after the RTL was frozen)

The last three required changes to firmware and tests only, not to the chip itself.

## Current design

| | |
|---|---|
| Process | IHP 130 nm SG13CMOS5L |
| Size | 8 × 4 Tiny Tapeout tiles |
| Sign-off clock | 33 MHz |
| Estimated maximum clock (slow / typical) | 39.1 / 61.9 MHz, post-route STA |
| Layout | 41.4% utilization; DRC, LVS and antenna checks passed |
| Verification | Random RTL/model comparisons, formal safety proofs, protocol decoding, gate-level simulation |

These are simulation and layout results, not measurements from fabricated silicon.

## Where to start

- [Project write-up](docs/WRITEUP.md) — the design, results and what changed along the way.
- [Firmware](firmware/) — example programs for each protocol.
- [Hardware](src/) — Verilog for the engines, FIFOs, host SPI and top level.
- [Tests](test/) — verification and instructions for running the tests.
- [Tools](tools/) — Python assembler, reference model and host interface.

For programming details, see the [instruction set](docs/ISA.md), [execution semantics](docs/SEMANTICS.md) and [register map](docs/REGISTERS.md).

## Benchmark and demo

- [Bit-pipe benchmark](docs/BENCHMARKS.md) — compares NRZI encoding in the bit pipe and software on the same engine.
- [Demo and submission checklist](docs/DEMO.md) — reproducibility, independent firmware challenge and FPGA plan.
- [Experimental raw USB receiver](firmware/experiments/usb_ls_raw_rx.ros) — initial NRZI capture only; not a full USB receiver. New model tests await execution.

## Run the tests

Install Icarus Verilog, sigrok-cli and the Python dependencies, preferably in a virtual environment.

```sh
python -m pip install -r test/requirements.txt
python tools/benchmark.py
PYTHONPATH=tools python -m pytest test/unit -q
make -C test
make -C test/engine
```

See [test/README.md](test/README.md) for result checking, mutation testing and gate-level setup.

## AI use and license

AI tools assisted with research, engineering, testing and documentation. Details and review status are in the [AI use log](docs/AI_USE.md).

Apache-2.0.
