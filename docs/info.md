<!---
This file is used to generate your project datasheet.
-->

## How it works

Rosetta is a programmable protocol emulator. Two cycle-exact I/O engines run
small programs (20-bit instructions, 32-word banks) that read and write pins and
wait on **absolute deadlines**, so every bit edge lands exactly on a tick grid.
Each engine also has a **programmable bit pipe**: a 16-bit CRC/LFSR with any
polynomial, a run-length detector for bit stuffing, and four LUT3 cells with
flip-flops that can drive pins directly. Line codes, stuffing and frame checks
are therefore configuration, not fixed logic: no block on the die is named after
a protocol.

Demonstrated in simulation on the full chip, each checked by sigrok decoders:
UART TX/RX, SPI master, I2C master (clock stretching, NACK), USB low-speed
transmit (NRZI, stuffing, CRC16), CAN 2.0A transmit (stuffing, CRC-15), and,
added after the RTL freeze as firmware only, WS2812, 1-Wire and JTAG.

Details: `docs/WRITEUP.md`, `docs/ISA.md`, `docs/SEMANTICS.md`, `docs/REGISTERS.md`.

## How to test

The chip is controlled over an SPI slave port (mode 0, HSCK at most clk/10):
`ui[0]` HCS_n, `ui[1]` HSCK, `ui[2]` HMOSI, `uo[0]` HMISO, `uo[1]` HIRQ.
Transactions are `0x02` (write) or `0x03` (read), a 16-bit address, then data.

1. Clock the design (signed off at 33 MHz; 61.9 MHz typical, estimated by post-route STA) and reset it.
2. Read address `0x300F`: it returns `0x52` ("R"), and `0x300E` returns the version.
3. Assemble a program, e.g. `PYTHONPATH=tools python -m rosetta.asm firmware/uart_tx.ros -o uart.hex`,
   and write it to instruction memory (4 bytes per word at `4 × address`).
4. Write the engine configuration at `0x1000 + 0x20·e` (pin windows, pin mask
   at offsets `0x10–0x12`), and optionally the bit pipe at `0x1800 + 0x20·e`.
5. Pulse restart (`0x3001`) and set enable (`0x3000`), then push data to the
   TX FIFO at `0x2000 + 0x10·e` and read results from offset 4.

`tools/host/rosetta_mp.py` does all of this from MicroPython on the demo board.
For example, `uart_tx.ros` on engine 0 with P13 (`uo[2]`) as TX sends bytes at
any rate set by the first FIFO word (ticks per bit).

## External hardware

None required for the basic demos (UART on `uo[2]` to a USB-serial adapter or a
logic analyser). Other protocols use the PMOD headers: I2C/1-Wire need pull-ups
on `uio` pins in open-drain mode; USB low-speed needs series resistors and a
1.5 kΩ pull-up on D−; CAN needs a 3.3 V CAN transceiver.
