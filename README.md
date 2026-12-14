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

## Status: RTL frozen, layout clean

- RTL frozen at tag `rtl-freeze`: 2 engines with bit pipes, 8x4 tiles,
  41.4% utilisation, DRC / LVS / antenna clean, gate-level tests pass.
  Timing: 39.1 MHz worst corner, 61.9 MHz typical (signed off at 33 MHz).
- Protocols, each checked by an independent decoder: UART TX/RX, SPI, I2C,
  USB low-speed TX, CAN TX; after the freeze, firmware only: WS2812, 1-Wire,
  JTAG.
- Verification: normative semantics, lockstep golden model, constrained random,
  16/16 planted RTL bugs caught, formal k-induction proof of engine safety
  properties, sigrok oracles, gate-level simulation.

Read [docs/WRITEUP.md](docs/WRITEUP.md) for the full story, including every
bug the verification found.

## Use of AI tools

This project uses Claude (Anthropic) and OpenAI Codex as research and engineering
assistants. Contributions and pending author review are logged in docs/AI_USE.md,
as the competition rules require.

## License

Apache-2.0
