# Plan — deadline 2027-01-18 23:59 AoE

Cut order if we slip: (1) LUT cells → fixed NRZI/Manchester options, (2) 10BASE-T, (3) fourth engine.

| Week | Dates | Goal | Done when |
|---|---|---|---|
| 1 | Dec 13–20 | ISA frozen at v1.0; assembler; Python golden model; one engine in RTL | UART TX passes against the sigrok `uart` decoder |
| 2 | Dec 21–27 | Host SPI, FIFOs, 4 engines, pin muxing; UART RX, SPI modes 0–3, I2C 100/400 kHz | All pass sigrok decoders; first 8x4 GDS run, timing report |
| 3 | Dec 28–Jan 3 | Bit pipe (CRC, RUN, LUT cells); USB low-speed TX/RX in sim; FPGA build | Tag `rtl-freeze` |
| 4 | Jan 4–10 | Firmware-only protocols after freeze: JTAG, SWD, PS/2, 1-Wire, WS2812, CAN; formal proofs; timing closure at 48 MHz | Precheck passes; USB keyboard enumerates on a real PC from the FPGA build (stretch) |
| 5 | Jan 11–18 | Write-up, architecture diagrams, demo video, final precheck | Submission form sent |

## Open decisions

- Instruction memory in flops (safe) vs an IHP SRAM macro (dense, unproven in silicon).
- Verilog vs Hardcaml for the RTL. Verilog chosen for speed; revisit only if time allows.
