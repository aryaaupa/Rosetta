# Demonstration and submission checklist

## Three-minute demo

The point of the demo is to explain why the chip is flexible, not to list every protocol.

| Time | Screen | Talking point |
|---|---|---|
| 0:00–0:25 | Architecture in the write-up | Same engines, different firmware; generic bit pipe instead of dedicated protocol blocks |
| 0:25–0:55 | UART waveforms from both engines | Independent bit timing and exact deadline grid |
| 0:55–1:30 | USB/CAN decoded waveform | CRC, NRZI and stuffing are configuration, not dedicated blocks |
| 1:30–1:55 | NRZI benchmark output | Explain the software baseline, scope and measured model cycles |
| 1:55–2:20 | Git diff against rtl-freeze and post-freeze protocol tests | Demonstrate that WS2812, 1-Wire and JTAG needed no RTL edits |
| 2:20–2:45 | Routed layout and verified CI artifacts | Explain why four engines became two; distinguish STA from silicon data |
| 2:45–3:00 | Limitations and next step | USB RX experiment is not a complete receiver; physical verification remains |

Use actual captured test output. If FPGA hardware is unavailable, say that the demo is simulation-only.

## Reproduce the evidence

```sh
python tools/benchmark.py
PYTHONPATH=tools python -m pytest test/unit -q
make -C test/engine
python -m cocotb_tools.check_results test/engine/results.xml
make -C test
python -m cocotb_tools.check_results test/results.xml
git diff --exit-code rtl-freeze -- src/
```

## Independent firmware challenge

Give a reviewer only the ISA, register map, assembler and a clean checkout at the RTL freeze. Ask them to implement a small new protocol, for example a PS/2 receiver or a simple synchronous custom bus, without changing src/. Have them record time spent, documentation issues, assembled program size, decoding evidence and any limits. Keep the reviewer's actual results; do not represent this challenge as completed before someone does it.

## FPGA check

The existing [FPGA workflow](../.github/workflows/fpga.yaml) builds for the Tiny Tapeout ASIC simulator ICE40UP5K. In GitHub Actions, select fpga and Run workflow on main. Confirm place-and-route and resource use; do not assume the 8x4 ASIC fits that FPGA. If it fits and compatible hardware is available, start with UART and SPI, then USB electrical interfacing and receive/turnaround. Capture traces and record board, clock, wiring and firmware version. Do not claim USB enumeration before a host actually enumerates a device.

## CI and layout

The Dec 14 run [49400768419](https://github.com/aryaaupa/Rosetta/actions/runs/49400768419) for be8416d passed GDS, Tiny Tapeout precheck and gate-level tests; its viewer failed at GitHub Pages deployment (HTTP 404). The layout and gate-level jobs are distinct from the viewer.

Enable GitHub Pages using the repository's [Pages settings](https://github.com/aryaaupa/Rosetta/settings/pages), with GitHub Actions as source, then retry the viewer. The Dec 15 documentation commit's workflows failed before steps ran and their logs were unavailable; inspect GitHub's run annotations and account runner/billing availability. Do not bypass failed checks or label CI green until the current submission commit actually passes.

## Before submitting

- [ ] Review the new benchmark and raw receiver test; capture passing output.
- [ ] Complete an independent firmware challenge or clearly label it pending.
- [ ] Confirm submission commit's test, engine, GDS, precheck and gate-level results.
- [ ] Verify Pages viewer or document its separate deployment status.
- [ ] Attempt FPGA build; record actual outcome.
- [ ] Record demo and review the write-up and AI use disclosure.
- [ ] Submit the competition form by the deadline.
