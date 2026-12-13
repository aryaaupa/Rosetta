# Plan — deadline 2027-01-18 23:59 AoE

The fourth engine has already been cut for area: the current default is three
engines and three instruction banks. Further cut order: USB low-speed, then LUT
cells → fixed NRZI/Manchester options.

Gate-level simulation of the hardened netlist runs on every protocol test from week 2 (the competition page strongly recommends it).

| Week | Dates | Goal | Done when |
|---|---|---|---|
| 1 | Dec 13–20 | ISA frozen at v1.0; assembler; Python golden model; one engine in RTL | UART TX passes against the sigrok `uart` decoder |
| 2 | Dec 21–27 | Host SPI, FIFOs, 3 engines, pin muxing; UART RX, SPI modes 0–3, I2C 100/400 kHz | All pass sigrok decoders; first 8x4 GDS run, timing report |
| 3 | Dec 28–Jan 3 | Bit pipe (CRC, RUN, LUT cells); USB low-speed TX/RX in sim; FPGA build | Tag `rtl-freeze` |
| 4 | Jan 4–10 | Firmware-only protocols after freeze: JTAG, SWD, PS/2, 1-Wire, WS2812, CAN, SMBus; formal proofs; timing closure at 48 MHz | Precheck passes; USB keyboard enumerates on a real PC from the FPGA build (stretch) |
| 5 | Jan 11–18 | Write-up, architecture diagrams, demo video, final precheck | Submission form sent |

## Decisions

Settled in docs/ISA.md §8: flip-flop instruction memory, 48 MHz target, three engines (parameterised; reduced from four for area), no 10BASE-T. Verilog for the RTL.
