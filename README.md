# Rosetta — a programmable protocol emulator ASIC

Entry for the [Jane Street protocol emulator ASIC competition](https://blog.janestreet.com/protocol-emulator-asic-competition/),
built on Tiny Tapeout for IHP 130 nm SG13CMOS5L, 8x4 tiles, signed off at 33 MHz.

Rosetta speaks hardware protocols from firmware. Two cycle-exact I/O engines,
timed by absolute deadlines, each own a **programmable bit pipe** (CRC/LFSR,
run-length detector, four LUT3 cells) that makes line coding, bit stuffing and
frame checks configuration rather than silicon. No block on the die is named
after a protocol. USB low-speed and CAN transmit run as firmware plus a few
configuration bytes. Start with [docs/WRITEUP.md](docs/WRITEUP.md).

## What is different

| | RP2040 PIO | Rosetta |
|---|---|---|
| Timing | Pad every path to equal length; fractional divider | Absolute deadlines (`tick`) on a free-running time base; drift-free fractional rates in firmware |
| Line coding, CRC, stuffing | Firmware only (slow) or not at all | Programmable bit pipe planned; not present in current RTL |
| Late events | Silent | `LATE` flag: a missed deadline is detectable in silicon |
| Waits | No timeout | `wait ... timeout` on any condition |
| Undefined encodings | Some | None: reserved opcodes halt and flag |
| Host | On-chip bus | SPI slave usable by any MCU, with single-step debug |

## Verification

1. **Independent oracle.** UART TX, SPI and I2C waveforms are decoded with
   [sigrok](https://sigrok.org), alongside emulated-device checks. UART RX is
   tested with baud skew and an invalid stop bit.
2. **Golden model.** A Python instruction-level model runs in lockstep with the
   RTL under constrained-random programs.
3. **Formal (planned).** SymbiYosys proofs of instruction and FIFO/deadline invariants.
4. **Firmware timing checker (planned).** The current assembler validates syntax,
   encoding and program layout; it does not prove deadlines.
5. **Flexibility proof (planned).** Freeze RTL before adding further firmware-only protocols.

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

- Chip top level: host SPI port, register map (docs/REGISTERS.md), 2 engines with bit pipes,
  banked instruction memory with ownership faults, pin mux, open-drain I/O
- Firmware verified on the full chip:
  - UART TX on all engines at once, decoded by sigrok at different rates
  - UART RX with driven frames (±2% baud error, framing errors dropped)
  - SPI master mode 0, checked by an emulated slave and sigrok in both directions
  - I2C start/stop, ACK/NACK and clock stretching, checked by an emulated slave and sigrok
- Engine verification: lockstep with the golden model (200 random programs ×
  1,000 cycles), directed edge timing and cycle-exact UART TX including 12 Mbaud
- Mutation testing: 11/11 planted bugs caught after a passing unmodified baseline;
  fresh XML and executed assertions are required, and tool failures abort scoring
- Pure-Python assembler and mutation-runner regressions:
  `PYTHONPATH=tools python -m pytest test/unit -q`
- Area: the first layout run with 4 engines did not fit (1.105 mm² of cells);
  then 3 engines; with the bit pipe, 2 engines (routing failed at 60.8%).

Bugs and constraints found by verification:

| Found by | Bug |
|---|---|
| random lockstep | RTL counter overflow: 32 + 32 wrapped to 0 |
| random lockstep | model applied a FIFO push after a same-cycle pop |
| mutation testing | test hole: edge polarity was never checked |
| emulated I2C slave | firmware enabled the drivers before setting SDA high, a false START |
| layout flow | 4 engines did not fit the 8x4 area; reduced to 3, new layout pending |
| assembler regression | invalid origins, misplaced layout directives and ignored operands produced invalid programs |
| mutation-runner regression | missing simulator was falsely reported as 11/11 mutants caught |
| root-directory invocation | make -C resolved sources relative to the caller instead of the test directory |

## Use of AI tools

This project uses Claude (Anthropic) and OpenAI Codex as research and engineering
assistants. Contributions and pending author review are logged in docs/AI_USE.md,
as the competition rules require.

## License

Apache-2.0
