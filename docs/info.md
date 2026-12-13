<!---
This file is used to generate your project datasheet.
-->

## How it works

Rosetta is a programmable protocol emulator. Three I/O engines run small programs
that read pins, write pins and wait on absolute deadlines, so protocols such as
UART, SPI and I2C are firmware loaded over the host SPI port after fabrication.
A programmable bit pipe (CRC/LFSR, run-length detector, LUT4 cells) is planned
but not implemented in the current RTL. See docs/ISA.md and docs/REGISTERS.md.

## How to test

Hold rst_n low, release it, and load a program over the host SPI port
(HCS_n/HSCK/HMOSI on ui[0..2], HMISO on uo[0]). Configure the engine's pin mask,
windows and start/wrap addresses, then issue RESTART and ENABLE through the
global registers. Three 32-word banks default to owners 0, 1 and 2. UART and
SPI-master active-low idle signals need the pin setup described in docs/REGISTERS.md.

## External hardware

None required. Protocol pins P0–P18 connect to whatever device is being emulated.
