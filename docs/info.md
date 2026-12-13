<!---
This file is used to generate your project datasheet.
-->

## How it works

Rosetta is a programmable protocol emulator. Four I/O engines run small programs
that read pins, write pins and wait on absolute deadlines, so protocols such as
UART, SPI and I2C are firmware loaded over the host SPI port after fabrication.
Each engine has a programmable bit pipe (CRC/LFSR, run-length detector, LUT4
cells) for line coding and frame checks. See docs/ISA.md.

## How to test

Hold rst_n low, release it, and load a program over the host SPI port
(HCS_n/HSCK/HMOSI on ui[0..2], HMISO on uo[0]). The current build is a placeholder
that keeps all pins in a safe state.

## External hardware

None required. Protocol pins P0–P18 connect to whatever device is being emulated.
