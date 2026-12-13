# Rosetta — a programmable protocol emulator ASIC

Entry for the [Jane Street protocol emulator ASIC competition](https://blog.janestreet.com/protocol-emulator-asic-competition/),
built on Tiny Tapeout for IHP 130 nm SG13CMOS5L, 8x4 tiles, 48 MHz target.

Rosetta speaks hardware protocols from firmware. Three cycle-exact I/O engines
run small programs; each engine has a **programmable bit pipe** (a generic
CRC/LFSR unit, a run-length detector and four LUT4 cells) so line codes,
bit stuffing and frame checks are configuration, not silicon. No block on the
die is named after a protocol.

## What is different

| | RP2040 PIO | Rosetta |
|---|---|---|
| Timing | Pad every path to equal length; fractional divider | Absolute deadlines (`tick`) on a free-running time base; drift-free fractional rates in firmware |
| Line coding, CRC, stuffing | Firmware only (slow) or not at all | Programmable bit pipe: polynomial unit, run-length unit, LUT4 cells |
| Late events | Silent | `LATE` flag: a missed deadline is detectable in silicon |
| Waits | No timeout | `wait ... timeout` on any condition |
| Undefined encodings | Some | None: reserved opcodes halt and flag |
| Host | On-chip bus | SPI slave usable by any MCU, with single-step debug |

## Verification approach (planned)

1. **Independent oracle.** Every protocol test dumps pin waveforms and decodes
   them with [sigrok](https://sigrok.org) protocol decoders, which neither the
   RTL nor the firmware authors wrote.
2. **Golden model.** A Python instruction-level model runs in lockstep with the
   RTL under constrained-random programs.
3. **Formal.** SymbiYosys proofs that each instruction matches docs/ISA.md and
   that FIFO and deadline invariants hold.
4. **Firmware timing checker.** The assembler proves each program meets its
   deadlines before it is loaded.
5. **Flexibility proof.** The RTL is frozen at tag `rtl-freeze`; every protocol
   added after that tag is firmware and configuration only, as the git history
   shows.

## Layout

```
src/        RTL (Verilog)
firmware/   protocol programs (.ros)
tools/      assembler and golden model (Python)
test/       chip-level cocotb test (make -C test)
test/engine engine tests: lockstep, sigrok, mutation (make -C test/engine)
docs/       ISA.md (instruction set), PLAN.md (schedule), info.md (datasheet page)
```

## Status (week 2)

- Chip top level: host SPI port, register map (docs/REGISTERS.md), 3 engines,
  banked instruction memory with ownership faults, pin mux, open-drain I/O
- Firmware, each verified on the full chip by an emulated device **and** sigrok:
  - UART TX (all engines at once, different rates)
  - UART RX (±2% baud error, framing errors dropped)
  - SPI master mode 0 (both directions)
  - I2C master (ACK/NACK, repeated START, clock stretching)
- Engine verification: lockstep with the golden model (200 random programs ×
  1,000 cycles), directed edge-timing test, 11/11 planted bugs caught
- Area: the first layout run with 4 engines did not fit (1.105 mm² of cells);
  now 3 engines with shared datapath units. Layout result pending.

Bugs found by the verification so far (all fixed):

| Found by | Bug |
|---|---|
| random lockstep | RTL counter overflow: 32 + 32 wrapped to 0 |
| random lockstep | model applied a FIFO push after a same-cycle pop |
| mutation testing | test hole: edge polarity was never checked |
| emulated I2C slave | firmware enabled the drivers before setting SDA high, a false START |
| layout flow | 4 engines did not fit the 8x4 area |

## Use of AI tools

This project uses Claude (Anthropic) as a research and engineering assistant,
directed and reviewed by the author. Each use is logged in docs/AI_USE.md, as
the competition rules require.

## License

Apache-2.0
