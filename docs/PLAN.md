# Project checklist

Submission deadline recorded in the original plan: January 18, 2027, 23:59 AoE.

## Completed in the current repository

- Two-engine RTL with programmable bit pipes and SPI host interface.
- Simulation demos for UART, SPI, I2C, USB low-speed TX and CAN TX.
- RTL frozen at `rtl-freeze`; WS2812, 1-Wire and JTAG added in firmware.
- Formal engine safety proofs, mutation testing and gate-level simulation.
- Routed 8 × 4 layout, signed off at 33 MHz.

## Before submission

- Review the final documentation and AI-use log.
- Check the latest CI results and submission artifacts against the frozen RTL.
- Run and verify the [bit-pipe benchmark](BENCHMARKS.md) and experimental USB receive tests.
- Follow the [demo and submission checklist](DEMO.md), including CI recovery, FPGA feasibility and an independent firmware challenge.
- Treat FPGA or physical-device testing, USB RX and other protocol extensions as future work unless completed and verified.

See [WRITEUP.md](WRITEUP.md) for design decisions and reported results.
