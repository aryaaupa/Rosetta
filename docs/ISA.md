# Rosetta ISA — Draft v0.3

Status: **draft, open for review.** Exact execution semantics are normative in
[SEMANTICS.md](SEMANTICS.md) (v0.3), which wins where the two differ. Field widths and encodings will change while
the RTL is built; every change is recorded in the changelog at the bottom.

## 1. Design principles

1. **No silicon is named after a protocol.** There is no UART block, no USB
   block, no "CAN stuffing" block. Every hardware helper is a generic primitive
   (a time base, a polynomial unit, a run-length detector, lookup tables) that a
   protocol *uses*. A protocol the designers never thought of should need only
   firmware and a configuration image.
2. **Time is absolute, not counted.** PIO-style engines hit timing by padding
   every code path to the same length. Rosetta engines also have a *deadline*
   register: `tick` schedules the next event against a free-running time base,
   so branches between events cost nothing as long as they finish in time.
   This makes drift-free fractional bit rates and multi-branch decoders easy to
   write and easy to verify.
3. **Programmable logic, not just a programmable program.** Each engine owns a
   small bit pipe with four LUT4 cells. Line codes (NRZI, Manchester,
   differential, inversion, SE0 forcing) are truth tables in a configuration
   image, not gates.
4. **Every encoding is defined.** Reserved opcodes halt the engine and set an
   error flag that the host can read. There is no undefined behaviour to fuzz
   around.
5. **Timing is checkable before it runs.** Every instruction takes exactly one
   engine tick plus its delay field, except the documented stalls (`wait`,
   blocking `push`/`pull`, `tick` with wait). The assembler uses this to report
   worst-case cycles between deadlines and rejects programs that can miss one.

## 2. Programmer's model

### 2.1 Chip-level

| Resource | Count | Notes |
|---|---|---|
| Engines | 2 (E0–E1), `NUM_ENGINES` parameter; TX/RX FIFOs 2 words each; each with a bit pipe | Independent, all run at `clk` (target 48 MHz signed off, 60 MHz typical) |
| Instruction memory | 2 banks × 32 × 20 bit | Each bank has one owner engine (configurable); an engine may own several banks (programs up to 96 words) |
| Protocol pins | 19 (P0–P18) | See §6 |
| Shared flags | 8 (F0–F7) | Set, clear and wait from any engine; readable and writable by host; F7–F4 can raise the host IRQ |
| Host port | SPI slave, mode 0 | Loads programs and configuration, moves FIFO data, debugs |

### 2.2 Per-engine registers

| Register | Width | Description |
|---|---|---|
| `PC` | 7 | Program counter (absolute word address within the engine's banks) |
| `X`, `Y` | 16 | General scratch registers. `Y` doubles as the `wait` timeout counter |
| `OSR` | 32 | Output shift register, filled by `pull` (or autopull) from the TX FIFO |
| `ISR` | 32 | Input shift register, drained by `push` (or autopush) into the RX FIFO |
| `NOW` | 16 | Free-running time base. Increments once per engine tick (after the clock divider) |
| `DL` | 16 | Deadline. `tick` modifies it; waiting completes when `NOW == DL` |
| `CRC` | 32 | Polynomial unit state (§5.1) |
| `RUN` | 4 | Run-length counter (§5.2) |
| `ODR` | 19 | Output data latches for the engine's mapped pins |
| `OER` | 19 | Output enable latches (bidirectional pins only) |
| `TXF`, `RXF` | 4 × 32 each | TX and RX FIFOs to the host |
| `ST` | 8 | Status flags: `TIMEOUT`, `LATE`, `RUNHIT`, `CRCOK`, `TXEMPTY`, `RXFULL`, `ERR`, `HALT` |

### 2.3 Clocking

Each engine has a 16-bit integer clock divider (`DIV`, 0 = divide by 1). There is
**no** fractional divider: fractional rates are produced exactly by adding
alternating increments to `DL` (for example 115200 baud at 48 MHz is 416.67
ticks per bit: add 417, 417, 416 in rotation and the error never exceeds one
tick or accumulates). This saves
area and keeps the jitter deterministic and visible in the program.

`LATE` is set when an engine executes `tick` with wait and the deadline has
already passed (`DL − NOW` wraps negative). Firmware can test it; the host can
read it. A correct program never sets it, so it doubles as a silicon-level
assertion.

## 3. Instruction format

All instructions are 20 bits.

```
 19   16 15      11 10                                 0
+-------+----------+------------------------------------+
|  OP   |  DS[4:0] |              ARGS[10:0]            |
+-------+----------+------------------------------------+
```

`DS` is split per engine by `SIDE_BITS` (0–3): the top `SIDE_BITS` bits drive
the side-set pins on the same tick the instruction issues; the remaining bits
are a delay of 0–31 extra ticks (fewer when side-set is used). Side-set pins
may be routed through a LUT cell (§5.3), so side-set can drive line-coded
outputs.

## 4. Instructions

| OP | Mnemonic | ARGS layout | Summary |
|---|---|---|---|
| 0x0 | `jmp` | `[10:7] cond`, `[6:0] addr` | Conditional branch |
| 0x1 | `wait` | `[10] pol`, `[9:7] src`, `[6] T`, `[5:0] idx` | Stall until a condition holds, optional timeout |
| 0x2 | `in` | `[10:8] src`, `[7:3] count`, `[2] B` | Shift bits into `ISR` (count 0 = 32) |
| 0x3 | `out` | `[10:8] dst`, `[7:3] count`, `[2] B` | Shift bits out of `OSR` |
| 0x4 | `push`/`pull` | `[10] dir`, `[9] iff`, `[8] blk` | FIFO transfer (PIO semantics) |
| 0x5 | `mov` | `[10:8] dst`, `[7:6] op`, `[5:3] src` | Copy with none / invert / bit-reverse / increment |
| 0x6 | `set` | `[10:8] dst`, `[7:0] data` | Immediate write |
| 0x7 | `flag` | `[10:9] mode`, `[8] rel`, `[2:0] idx` | Set, clear, or set-and-wait-clear a shared flag |
| 0x8 | `tick` | `[10] W`, `[9:8] mode`, `[7:0] imm` | Move the deadline; optionally wait for it |
| 0x9 | `alu` | `[10:8] op`, `[7] dst`, `[6:0] imm` | Small arithmetic on `X`/`Y` |
| 0xA | `bit` | `[10:8] unit`, `[7:0] ctl` | Control the bit pipe (CRC, RUN, LUT cells) |
| 0xB–0xF | reserved | — | Halt engine, set `ERR` |

### 4.1 `jmp cond, addr`

| cond | Name | Taken when |
|---|---|---|
| 0 | (always) | always |
| 1 | `!x` | `X == 0` |
| 2 | `x--` | `X != 0`, post-decrement |
| 3 | `!y` | `Y == 0` |
| 4 | `y--` | `Y != 0`, post-decrement |
| 5 | `x!=y` | `X != Y` |
| 6 | `x<y` | `X < Y` (unsigned) |
| 7 | `pin` | mapped `JMP_PIN` is high |
| 8 | `!osre` | `OSR` not exhausted (shift count < `PULL_THRESH`) |
| 9 | `run` | run-length unit hit (`RUNHIT`) — used for bit stuffing |
| 10 | `crcok` | `CRC == RESIDUE` — used for frame check |
| 11 | `timeout` | last `wait` ended by timeout |
| 12 | `late` | `LATE` is set (clears it) |
| 13 | `flag` | shared flag `FLAG_SEL` is set |
| 14 | `lut` | LUT cell 0 output is high |
| 15 | `txe` | TX FIFO empty |

### 4.2 `wait pol, src, idx [timeout]`

`src`: 0 = absolute pin `idx`, 1 = mapped input `IN_BASE+idx`, 2 = shared flag,
3 = LUT cell output, 4 = edge on mapped input (pol 1 rising, 0 falling),
5 = any edge, 6 = `NOW[5:0] == idx`, 7 = TX FIFO not empty.

With `T = 1` the wait also ends when `Y` (decremented each tick) reaches 0;
`TIMEOUT` records which happened. This gives I2C clock stretching, CAN
arbitration windows and USB turnaround limits without a second counter loop.

Inputs pass through a 2-flop synchronizer. Edge detection compares the last two
synchronized samples. With `DIV = 0`, the instruction after an edge `wait` runs
exactly 3 ticks after the pad changes (tested in `test/engine/test_edges.py`).

### 4.3 `in`, `out`

`in` sources: pins (mapped), `X`, `Y`, null (zeros), `ISR`, `OSR`, `LUT` (cell
outputs 0–3), `CRC`. `out` destinations: pins, `X`, `Y`, null, `PINDIRS`, `PC`,
`ISR`, `EXEC` (execute the shifted word as an instruction).

Bit `B` routes each shifted bit through the bit pipe: it is fed to the CRC and
run-length units and appears on the bit-pipe source bus (§5.4) for the LUT
cells. Shift direction, autopull/autopush and thresholds are per-engine
configuration, as on PIO.

### 4.4 `tick W, mode, imm`

| mode | Effect |
|---|---|
| 0 | `DL ← DL + imm` (steady bit clock, no drift) |
| 1 | `DL ← NOW + imm` (resynchronise, e.g. after a start-bit edge) |
| 2 | `DL ← DL + X` (rates larger than 255 ticks, or computed rates) |
| 3 | `DL ← NOW + X` |

With `W = 1` the engine then stalls until `NOW == DL`. If the deadline has
already passed it does not stall and sets `LATE`. `imm = 0` with mode 1 and
`W = 1` is a cheap "resync now" barrier.

The instruction after a waiting `tick` executes on the tick where `NOW == DL`,
so every pin change can be placed exactly on a deadline. Example: the UART
transmitter in `firmware/uart_tx.ros` (tested against sigrok's UART decoder at
divisors from 4 to 48 ticks per bit):

```
        pull  block
        tick  now+1            ; DL = next tick
        set   pins, 0          ; start bit, runs at NOW == DL
        tick  dl+x
        set   y, 7
bit:    tick  wait             ; next instruction runs exactly at DL
        out   pins, 1
        tick  dl+x
        jmp   y--, bit         ; loop overhead is free: it runs before DL
        tick  wait
        set   pins, 1          ; stop bit
        tick  dl+x, wait
```

The loop body between deadlines is 4 ticks, so any `X >= 4` gives exact bit
times (12 Mbaud at 48 MHz). A future version of the assembler will prove such
bounds automatically.

### 4.5 `alu op, dst, imm`

`op`: add signed 7-bit immediate (the assembler turns `sub x, 5` into add −5),
and, or, xor with 7-bit immediate, shift left / right by 0–15, add the other
register, subtract the other register. `dst` = `X` or `Y`.

### 4.6 `bit unit, ctl`

`unit` 0 = CRC (reset to `CRC_INIT`, enable/disable feeding, select feed
source), 1 = RUN (reset, set match value 0/1/either, enable), 2 = LUT (load the
cell FF values from `ctl[3:0]`, enable/disable cell clocking), 3 = FORCE
(set the 4 force bits on the source bus, used for things like USB SE0).

## 5. Bit pipe

One per engine. All behaviour is set by configuration registers; none of it is
protocol-specific.

### 5.1 Polynomial unit (CRC / LFSR)

Serial Galois LFSR of width `CRC_W` (1–32), polynomial `CRC_POLY`, initial
value `CRC_INIT`, check value `CRC_RES`. Fed one bit per shifted bit when
enabled. Covers CRC-5/CRC-16 (USB), CRC-15 (CAN), CRC-32 (Ethernet), CRC-8
(SMBus PEC, 1-Wire), and PRBS generation / scrambling (feed zeros, read
output).

### 5.2 Run-length unit

Counts consecutive bits equal to `RUN_MATCH` on the bit stream; raises
`RUNHIT` when the count reaches `RUN_N` (1–15) and resets. Firmware inserts or
removes the stuff bit (`jmp run, stuff`). Covers USB (six 1s, after NRZI),
CAN (five equal bits), HDLC/SDLC (five 1s), and long-run detection for
line-idle sensing.

### 5.3 LUT cells

Four cells. Each cell is a LUT4 (16-bit truth table) with an optional output
flip-flop and clock-enable select (every tick, or bit strobe only). Each of
its four inputs selects one of the 16 bit-pipe sources (§5.4). Any cell output
can replace the data of any of the engine's output pins, and cells can feed
each other, so small sequential encoders/decoders can be built:

| Line code | Cells used |
|---|---|
| NRZI (USB) | 1 cell, registered: `q' = q XOR NOT bit` |
| NRZI decode | 2 cells: a registered copy of the pin, then `bit = NOT (pin XOR pin_prev)` |
| Manchester (10BASE-T, DALI) | 1 cell: `bit XOR phase` |
| Differential pair | 2 cells: `p`, `NOT p` |
| USB D+/D- with SE0 | 2 cells: `D+ = NRZI & !force0`, `D- = !NRZI & !force0` |
| Parity accumulation | 1 cell, registered XOR |

### 5.4 Source bus (per engine, 16 signals)

| Index | Signal |
|---|---|
| 0 | last bit shifted by `out` (B=1) |
| 1 | last bit shifted by `in` (B=1) |
| 2 | bit strobe (one tick pulse per shifted bit) |
| 3 | phase (toggles on every `tick` deadline hit) |
| 4–7 | LUT cell outputs 0–3 |
| 8–11 | mapped inputs `IN_BASE+0` … `+3` (synchronised) |
| 12 | CRC most significant bit |
| 13 | `RUNHIT` |
| 14–15 | force bits 0–1 (`bit force`) |

## 6. Pins

| Pins | Physical | Direction | Modes |
|---|---|---|---|
| P0–P7 | `uio[0..7]` | bidirectional | push-pull, open-drain (drive-low only), input |
| P8–P12 | `ui_in[3..7]` | input | input |
| P13–P18 | `uo_out[2..7]` | output | push-pull |
| host | `ui_in[0..2]`, `uo_out[0..1]` | fixed | `HCS_n`, `HSCK`, `HMOSI`, `HMISO`, `HIRQ` |

Each engine has PIO-style windows (`OUT_BASE/COUNT`, `SET_BASE/COUNT`,
`SIDE_BASE`, `IN_BASE`, `JMP_PIN`) over P0–P18. When two engines drive the
same pin, the higher-numbered engine wins and the host can read a conflict
bit. Open-drain mode makes I2C, 1-Wire and wired-AND buses (CAN via
transceiver) direct.

## 7. Host interface (summary)

SPI mode 0, `HSCK ≤ clk/4`. Frame: 1 command byte (`R/W`, space, burst),
2 address bytes, then data with auto-increment. Spaces: instruction memory,
engine configuration, bit-pipe configuration, FIFOs, debug. Debug supports
halt, single-step, `PC/X/Y/ISR/OSR/NOW/DL` readback and instruction injection
(`EXEC`). Full register map: `docs/REGISTERS.md` (to be written).

## 8. Decisions (from the competition page and Tiny Tapeout docs)

- **Instruction memory is flip-flops, not an SRAM macro.** The competition page
  says there is no CMOS5L silicon back yet, and Tiny Tapeout's own CMOS5L SRAM
  example says its power scheme is not proven in silicon. Winners get their chip
  on a board, so a dead memory would mean a dead demo. 4 × 32 × 20 bits is about
  2,560 flops, roughly a tenth of the 8x4 area.
- **Update (week 3): two engines, each with a bit pipe.** With the bit pipe
  on three engines, placement reached 60.8% and detailed routing failed
  (OpenROAD DRT-0218 after a congested global route). Flexibility is the
  main criterion and the bit pipe carries it, so the third engine went
  instead: 21.4k gates against 31.5k.
- **Update (week 2): three engines, not four.** The first full layout run
  synthesised four engines to 1.105 mm² of cells in a ~1.22 mm² area and
  failed placement. Measuring area per instruction showed no single culprit,
  so instead of lowering the clock the design dropped to three engines (and
  three 32-word banks) and shares one adder, one source mux and the shifters
  across instructions, as planned below.
- **Update (week 2, layout results).** With three engines and 2-word FIFOs
  the 8x4 layout completes: about 52% placement utilisation, DRC, LVS and
  antenna all clean. Static timing gave a maximum clock of 33.9 MHz at the
  slow corner (1.08 V, 125 °C), 54.2 MHz typical (1.2 V, 25 °C) and 84.5 MHz
  fast. Sign-off is therefore at **33 MHz worst case**; at room temperature
  the expected maximum is about 54 MHz, so the 48 MHz demo clock should
  work but is not guaranteed. All firmware timing is in ticks, so it runs
  at any clock with recalculated divisors.
- **Clock target 48 MHz, four engines, engine count is a parameter.** Tiny
  Tapeout confirmed 60 MHz is fine for the board clock and estimates pad output
  up to ~66 MHz, so pins are not the limit. 48 MHz gives exactly 32 clocks per
  low-speed USB bit. Another public entry with four PIO-style engines on 8x4
  reports 38 MHz worst case and ~62 MHz typical, so 48 MHz is plausible but
  not certain. `NUM_ENGINES` is a parameter: if the first full layout run (end
  of week 2) misses timing, drop to three engines rather than lowering the clock.
- **10BASE-T is out of scope.** At 48 MHz a 50 ns Manchester half-bit is 2.4
  clocks, so the jitter is too large; it needs exactly 60 MHz, and the
  competition page notes 10BASE-T needs about ±100 ppm, possibly a dedicated
  oscillator (the tested board measured +92 ppm). Low-speed USB, which fits
  48 MHz exactly, is the stretch goal instead. The ISA does not prevent a
  60 MHz Ethernet experiment on silicon later.
- **Gate-level simulation is part of the test suite.** The competition page
  strongly recommends it to catch design and tool errors.

## Changelog

- v0.1 (2026-12-13): first draft.
- v0.2 (2026-12-13): open questions resolved (§8).
- v0.3 (2026-12-13): exact semantics in SEMANTICS.md; wait source 7 = TX not empty; alu ops finalised; tested UART example.
