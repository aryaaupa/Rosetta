# Rosetta: a protocol emulator whose logic is programmable too

*Arya Upadhyay — Jane Street × Tiny Tapeout protocol emulator ASIC competition.
IHP 130 nm SG13CMOS5L, 8x4 tiles.*

> Every number here comes from a test or a layout log in this repository.
> RTL frozen at git tag `rtl-freeze`.

## 1. The idea in one paragraph

Most programmable I/O blocks (the RP2040's PIO and its descendants) make the
*program* flexible but keep the *bit-level logic* fixed: anything a protocol
needs below the instruction level — NRZI, Manchester, CRCs, bit stuffing — is
either done slowly in firmware or by a block named after one protocol.
Rosetta has two cycle-exact engines whose programs are timed by
**absolute deadlines**, and each engine owns a small **programmable bit pipe**:
a configurable CRC/LFSR, a run-length detector and four LUT4 cells with
flip-flops. There is no block on the die named after a protocol. USB
low-speed and CAN were brought up as firmware plus a few configuration
bytes, and checked bit for bit by independent decoders.

## 2. Architecture

```mermaid
flowchart LR
  host[Host MCU] -- SPI --> regs[Registers + instruction memory<br/>2 banks x 32 x 20 bit]
  regs --> E0 & E1
  subgraph E0[Engine]
    seq[Sequencer<br/>11 instructions<br/>deadline timer] <--> bp[Bit pipe<br/>CRC/LFSR · run-length<br/>4 LUT4 cells]
  end
  E0 & E1 <--> mux[Pin mux<br/>open-drain] <--> pins[19 protocol pins]
  E0 & E1 <--> fifo[TX/RX FIFOs] <--> host
```

| Block | What it is |
|---|---|
| Engines | 2, each with PC, X/Y (16 bit), 32-bit shift registers, a 16-bit deadline register and free-running time base |
| Instruction memory | 2 banks × 32 words × 20 bits, flip-flops (not SRAM: unproven in CMOS5L silicon). Bank ownership is configurable; fetching from a bank you don't own halts with an error |
| Pins | 8 bidirectional (push-pull or open-drain), 5 input, 6 output, all through 2-flop synchronisers; highest engine wins a shared pin |
| Host | SPI slave, byte-addressed registers, burst access to the 2-word FIFOs |

Full details: [ISA.md](ISA.md), [SEMANTICS.md](SEMANTICS.md) (normative),
[REGISTERS.md](REGISTERS.md).

### 2.1 Time is absolute

`tick` moves a 16-bit deadline register and optionally waits for it. The rule
is simple and testable: *the instruction after a waiting tick executes on the
tick where `NOW == DL`*. Bit edges therefore land exactly on a grid no matter
how many branches ran in between, fractional bit rates are exact on average
(add 417, 417, 416 … for 115200 baud at 48 MHz), and a deadline that has
already passed sets a `LATE` flag the host can read — a silicon-level
assertion that the firmware kept up. That flag found two real firmware bugs
during bring-up (section 5).

### 2.2 The bit pipe

Single-bit `out … pipe` / `in … pipe` instructions and `bit strobe` feed a
per-engine pipe:

- **CRC/LFSR:** any polynomial up to 16 bits, any initial value and check
  value; `jmp crcok`, `in crc`.
- **Run-length unit:** counts 0s, 1s or equal neighbours up to 15 and raises
  `RUNHIT` (`jmp run`). This is bit stuffing for USB (six 1s), CAN (five equal
  bits) and HDLC.
- **Four LUT3 cells:** each of three inputs selects one of 8 signals (the bit
  being sent, the last bit, a phase that toggles on every deadline, a pin,
  cells 0–1, two firmware-set "force" bits). An earlier LUT4 / 16-source
  version cost 36% more area than the core it served; selectors dominated
  and no protocol used the extra sources, so they were cut.
  Cells may have a flip-flop, clocked every tick or only on strobes, and two
  pin overrides route cell flip-flops straight to pins. Cells only see lower
  cells combinationally, so no configuration can create a loop.

| Protocol need | How it is configured |
|---|---|
| USB NRZI | cell 0, flip-flop on strobes: `q' = bit ? q : !q` |
| USB D+/D− and SE0 | cells 1–2: `D+ = nrzi & !force0`, `D− = !nrzi & !force0` |
| USB bit stuffing | run unit, count 1s, N = 6 |
| USB CRC16 | CRC poly 0x8005, init 0xFFFF |
| CAN stuffing | run unit, equal neighbours, N = 5; cell 0 = last bit picks the stuff polarity |
| CAN CRC-15 | CRC poly 0x4599, width 15 |

## 3. Protocols demonstrated

All run on the full chip through the SPI host port, in simulation, against
emulated devices; each has an **independent** decoder as oracle.

| Protocol | Firmware | Oracle(s) |
|---|---|---|
| UART TX (both engines at once, different rates) | `uart_tx.ros` | sigrok `uart`; bit-grid timing check |
| UART RX (±2% baud error, framing errors dropped) | `uart_rx.ros` | generated waveform vs bytes read back |
| SPI master, mode 0, both directions | `spi_master.ros` | emulated slave; sigrok `spi` |
| I2C master: ACK/NACK, repeated START, clock stretching | `i2c_master.ros` | emulated slave; sigrok `i2c` |
| USB low-speed TX: DATA0 with stuffing + CRC16, ACK | `usb_ls_tx.ros` | sigrok `usb_signalling` + `usb_packet` (checks CRC16) |
| CAN 2.0A TX: stuffing + CRC-15 | `can_tx.ros` | independent CAN encoder (bit-exact); sigrok `can` |
| **Added after the RTL freeze** (firmware + tests only): | | |
| WS2812 / NeoPixel, 800 kHz | `ws2812.ros` | pulse widths exact to the clock; sigrok `rgb_led_ws281x` |
| 1-Wire master: reset/presence, READ ROM | `onewire.ros` | emulated device returns a ROM with CRC-8; sigrok `onewire_network` |
| JTAG master: IDCODE through the TAP state machine | `jtag.ros` | emulated IEEE 1149.1 TAP; sigrok `jtag` |

## 4. Verification

1. **A normative semantics document** ([SEMANTICS.md](SEMANTICS.md)) that
   the RTL, a Python golden model and the assembler are each written from
   independently.
2. **Lockstep:** 200 constrained-random programs × 1,000 cycles, random
   configuration including the bit pipe, every architectural register
   compared on every clock.
3. **Mutation testing:** 16 deliberate RTL bugs (5 in the bit pipe); all 16
   are caught. The runner only counts a mutant as caught when a test fails by
   assertion against an identical passing baseline, so tool errors cannot
   inflate the score.
4. **Independent protocol oracles:** sigrok decoders written by other people,
   plus emulated devices. Negative check: configuring a wrong CRC polynomial
   makes sigrok report `CRC16 ERROR` and the test fail.
5. **Formal proof:** k-induction (SymbiYosys + Z3) proves, for every program,
   configuration and input sequence, that the engine never pops an empty
   FIFO or pushes into a full one, never drives the non-existent pins
   P19–P31, keeps its shift counters in range, stays frozen while halted, and
   that an armed `tick … wait` never releases before its deadline. Three
   planted bugs (one per class) each make the proof fail, so the properties
   are not vacuous. `test/formal/`.
6. **Gate-level:** the chip-level tests use only top-level pins, so the same
   tests run on the hardened netlist in CI; they pass on the frozen layout.

### What the verification caught

| Found by | Bug |
|---|---|
| Random lockstep | RTL counter overflow: 32 + 32 wrapped to 0 |
| Random lockstep | Model applied a FIFO push after a same-cycle pop |
| Random lockstep | Model let LUT cells see state updated earlier in the same tick |
| Mutation testing | Test hole: edge polarity was never exercised |
| Emulated I2C slave | Firmware enabled drivers before raising SDA: a false START |
| `LATE` flag | USB firmware re-anchored its deadline too late, twice |
| sigrok `usb_packet` | NRZI reset state was K, producing a glitch packet at start-up |
| sigrok `can` | Test used identifier 0x7FF, which CAN forbids |
| Simulation X | FIFO exposed unwritten storage after a burst read drained it |
| Layout flow | Four engines did not fit (below) |

## 5. Physical design

| Step | Result |
|---|---|
| 4 engines, 4-word FIFOs | 1.105 mm² of cells for ~1.22 mm² of core; global placement failed |
| Per-instruction area ablation | no single culprit; shared one adder, one source mux and the shifters across instructions |
| 3 engines, 2-word FIFOs | ~52% utilisation; DRC, LVS, antenna clean |
| Timing (STA, max frequency) | 33.9 MHz slow (1.08 V, 125 °C), 54.2 MHz typical (1.2 V, 25 °C), 84.5 MHz fast |
| Sign-off | 33 MHz worst case; 48 MHz expected at room temperature (typical corner 61.9 MHz) |
| Bit pipe, first version | 0.80 mm² synthesised (~66% start-of-placement); config writes via a variable part-select alone cost ~2,000 gates |
| Main build at 70% density | detailed routing started with 41,864 violations and took 4 h; with DRC the run hit GitHub's 6 h limit |
| Bit pipe v0.6 on 3 engines, 60% density | 60.8% utilisation after resizing; detailed routing failed (DRT-0218, congested global route) |
| **2 engines with bit pipes (frozen)** | 21.4k gates; 41.4% utilisation; detailed routing converged to 0 violations; DRC, LVS, antenna pass; gate-level tests pass; whole flow 2 h 17 min |
| Timing, frozen design (post-route STA) | 39.1 MHz slow (1.08 V, 125 °C), 61.9 MHz typical, 94.7 MHz fast; no setup or hold violations at the 33 MHz sign-off |

Firmware is written in ticks, so it runs at any clock with recalculated
divisors; USB low-speed needs 22 ticks per bit at 33 MHz.

### Proving flexibility with git

The RTL is frozen at tag `rtl-freeze`. Every protocol in the "added after the
RTL freeze" rows was written afterwards; this command shows that no RTL file
changed since the tag:

```
git diff --stat rtl-freeze -- src/
```

## 6. Limitations

- USB is transmit-only so far; 10BASE-T was dropped (needs exactly 60 MHz
  and a tight oscillator).
- Output-only pins come out of reset low; signals that must idle high
  belong on bidirectional pins (documented in REGISTERS.md).
- The host link is SPI at `clk/10`; streaming protocols need the host to keep
  2-word FIFOs fed (bursts of 4 bytes per word).

## 7. Use of AI tools

Claude (Anthropic) was used as a research and engineering assistant under
the author's direction; each use is logged in [AI_USE.md](AI_USE.md). Every
result in this document comes from a test or tool log in the repository.
