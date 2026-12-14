# Rosetta execution semantics — v0.3 (normative)

This file is the contract between three independent implementations: the RTL
(`src/rosetta_engine.v`), the Python golden model (`tools/rosetta/model.py`)
and the assembler (`tools/rosetta/asm.py`). Where it disagrees with
`ISA.md`, this file wins. Every rule here is tested in lockstep.

## 1. Time

- `clk` is the chip clock. An engine **tick** happens on clock edges where the
  divider counter equals `DIV` (the counter then resets). `DIV = 0` means every
  clock is a tick.
- All engine state changes only on ticks. `NOW` increments by 1 (mod 2^16) on
  every tick, including ticks spent stalled, delayed or halted.
- On each tick the engine samples its input pins (already passed through the
  chip's 2-flop synchronizer). `PREV` holds the sample from the previous tick
  and is used for edge detection.

## 2. Issue, stall, delay

On each tick, exactly one of these happens:

1. **Halted** (`HALT` set): nothing besides `NOW`/`PREV`.
2. **Delay** (`DCNT > 0`): `DCNT ← DCNT − 1`.
3. **Execute** the current instruction (fetched from `PC`, or the pending
   `EXEC` word if one is pending). Side-set, if any, is applied on this tick
   whether or not the instruction stalls. If the instruction **stalls**, nothing
   else changes (except the explicit stall effects of `wait … T`, `flag` mode 2 and waiting `tick`, which use the `ARMED` bit) and it is re-executed on the next tick. If it **completes**,
   `DCNT ← delay` and the program counter advances (§3).

Side-set and the instruction may write the same pin on the same tick; the
side-set value wins.

## 3. Program counter

On completion of an instruction fetched from memory:

- if it jumped (taken `jmp`, `out pc`, `mov pc`), `PC ← target`;
- else if `PC == WRAP_TOP`, `PC ← WRAP_BOTTOM`;
- else `PC ← PC + 1` (mod 128).

An instruction executed from `EXEC` (`out exec`, `mov exec`) does not advance
`PC` unless it jumps. `out exec`/`mov exec` themselves complete normally
(advance `PC`), and the captured word runs on the next execute tick.

## 4. Pin model

Pins are a 32-bit virtual space; P0–P18 exist, P19–P31 read as 0 and writes
are ignored. Windows wrap modulo 32. Each engine has output latches `ODR` and
direction latches `OER` (1 = drive). A window write of `count` pins from
`base` replaces those latches with the low `count` bits of the value.

## 5. Instructions

`count` fields of 0 mean 32. `n` is the effective count.

| Instruction | Semantics |
|---|---|
| `jmp cond, a` | Evaluate cond (table A) on current state; `x--`/`y--` always decrement. Taken → `PC ← a`. |
| `wait pol, src, idx [T]` | Condition `c` per table B. If `c` → complete, `TIMEOUT ← 0`. Else if `T` and `Y == 0` → complete, `TIMEOUT ← 1`. Else if `T` → `Y ← Y − 1`, stall. Else stall. |
| `in src, n` | If autopush and `ISRC + n ≥ PUSH_THRESH` and RX full → stall. Else shift `n` low bits of source into `ISR` (left: `ISR ← ISR<<n \| v`; right: `ISR ← ISR>>n \| v<<(32−n)`), `ISRC ← min(32, ISRC+n)`; then if autopush and `ISRC ≥ PUSH_THRESH`: push `ISR`, `ISR ← 0`, `ISRC ← 0`. |
| `out dst, n` | If autopull and `OSRC ≥ PULL_THRESH`: if TX empty → stall; else `OSR ← pop`, `OSRC ← 0` this tick, then shift from the new value. Shift out `n` bits (right: low bits; left: high bits), `OSRC ← min(32, OSRC+n)`, write to dst (table D). |
| `push [iffull] [block]` | If `iffull` and `ISRC < PUSH_THRESH` → no-op. If RX full: block → stall; noblock → data dropped. Otherwise push `ISR`. In both non-stall cases `ISR ← 0`, `ISRC ← 0`. |
| `pull [ifempty] [block]` | If `ifempty` and `OSRC < PULL_THRESH` → no-op. If TX empty: block → stall; noblock → `OSR ← X` (zero-extended). Else `OSR ← pop`. `OSRC ← 0`. |
| `mov dst, op src` | `v ← op(src)` (table C/E); write to dst (table E). |
| `set dst, d` | Table F. |
| `flag mode, idx [rel]` | `rel`: `idx ← (idx & 4) \| ((idx + ENGINE_ID) & 3)`. Modes: 0 set; 1 clear; 2 set, then stall until clear (the set happens only on the first execute tick, tracked by a per-engine `ARMED` bit); 3 stall until set, then clear it and complete. Across engines on one tick: clears apply, then sets. |
| `tick mode, imm [wait]` | `DL ← base + inc` where base = `DL` (modes 0, 2) or `NOW` (modes 1, 3) and inc = `imm` (0, 1) or `X` (2, 3), mod 2^16. If wait: let `d = DL_new − (NOW + 1)` as signed 16-bit. `d < 0` → `LATE ← 1`, complete. `d = 0` → complete. Else stall. `DL` is computed only on the first execute tick (tracked by `ARMED`); on later stalled ticks the engine only checks `NOW + 1 == DL` and completes when it holds. **Effect: the instruction after a waiting `tick` executes on the tick where `NOW == DL`.** |
| `alu op, r, imm` | Table G. Results are 16-bit. |
| `bit unit, ctl` | v0.3: no effect (bit pipe arrives in v0.4). |
| reserved op | `ERR ← 1`, `HALT ← 1`. |

**Table A — jmp conditions:** 0 always; 1 `!x`; 2 `x--` (taken if X≠0); 3 `!y`;
4 `y--`; 5 `x!=y`; 6 `x<y` unsigned; 7 `pin` (JMP_PIN); 8 `!osre`
(`OSRC < PULL_THRESH`); 9 `run`; 10 `crcok`; 11 `timeout`; 12 `late` (taken if
LATE, and clears LATE); 13 `flag` (flag `FLAG_SEL`); 14 `lut`; 15 `txe` (TX
empty). In v0.3, 9, 10 and 14 are never taken.

**Table B — wait sources:** 0 `gpio` absolute pin idx; 1 `pin` pin
`IN_BASE+idx`; 2 `flag` flag `idx&7`; 3 `lut` cell `idx&3` (v0.3: reads 0);
4 `edge` mapped pin: pol 1 = rising (`PREV=0, now=1`), pol 0 = falling;
5 `anyedge` mapped pin changed (pol ignored); 6 `now` `NOW[5:0] == idx`;
7 `txne` TX FIFO not empty. For sources 0–3, 6, 7 the condition is
`value == pol`.

**Table C — mov ops:** 0 none; 1 `!` bitwise invert; 2 `::` bit reverse (32-bit);
3 `++` increment (32-bit).

**Table D — out destinations:** 0 `pins` (OUT window, `OUT_COUNT` pins, data
zero-extended); 1 `x`; 2 `y` (low 16 bits); 3 `null`; 4 `pindirs` (OUT
window); 5 `pc` (jump to `v[6:0]`); 6 `isr` (`ISR ← v`, `ISRC ← n`); 7 `exec`
(`v[19:0]` runs next).

**Table E — mov sources / destinations:**

| idx | source | destination |
|---|---|---|
| 0 | `pins` (32 bits from `IN_BASE`) | `pins` (OUT window) |
| 1 | `x` | `x` |
| 2 | `y` | `y` |
| 3 | `null` (0) | `dl` |
| 4 | `now` | `exec` |
| 5 | `status` | `pc` |
| 6 | `isr` | `isr` (`ISRC ← 0`) |
| 7 | `osr` | `osr` (`OSRC ← 0`) |

`status` = {`HALT`, `ERR`, `RXFULL`, `TXEMPTY`, `CRCOK`, `RUNHIT`, `LATE`, `TIMEOUT`} (bit 7…0).

**Table F — set destinations:** 0 `pins` (SET window, `SET_COUNT` ≤ 8);
1 `x` (`X ← d`); 2 `y`; 3 `pindirs` (SET window); 4 `xhi` (`X[15:8] ← d`);
5 `yhi`; 6 `stclr` (clear status bits set in `d`: TIMEOUT, LATE, RUNHIT,
CRCOK; others ignored); 7 reserved → `ERR`, `HALT`.

**Table G — alu ops** (`r` = X or Y, `o` = the other register):
0 `add r, simm7`; 1 `and r, imm7`; 2 `or r, imm7`; 3 `xor r, imm7`;
4 `shl r, imm[3:0]`; 5 `shr r, imm[3:0]`; 6 `add r, o`; 7 `sub r, o`.

## 6. Reset and enable

`rst_n` low: every register in this file is 0 (`PC ← 0`, `HALT ← 0`), all
pins are inputs. An engine with `ENABLE = 0` holds all state except that the
divider counter resets; `RESTART` (host pulse) sets `PC ← START_PC`, clears
`DCNT`, `HALT`, `ERR`, `EXEC` pending, `ISR/OSR` and their counts.

## 7. Bit pipe (v0.5)

One per engine. Configuration (host registers, docs/REGISTERS.md):
`CRC_POLY`, `CRC_INIT`, `CRC_RES` (16 bits each), `CRC_W` (width 1–16),
`CRC_FEED` (bit 0: feed bits from `out`, bit 1: feed bits from `in`),
`RUN_N` (0 = unit off, else 1–15), `RUN_MODE` (0: count 0s, 1: count 1s,
2 or 3: count equal neighbours), four LUT cells (`TT` 8 bits, three 3-bit
input selects, `REG`, `CE`), two pin overrides (`OVR`: enable, cell, pin).

State: `CRC` (16), `CRC_EN`, `RUN` count (4), `RUNHIT`, `LAST` (last
strobed bit), cell flip-flops `Q[3:0]`, `PHASE`, `FORCE[1:0]`.
All reset to 0.

### 7.1 Strobes

A **strobe** happens on a tick where one of these *completes*:

| Instruction | Strobe bit `r` | Feeds CRC? |
|---|---|---|
| `out dst, 1 pipe` | `v[0]` (the bit shifted out) | if `CRC_EN` and `CRC_FEED[0]` |
| `in src, 1 pipe`  | the bit shifted in | if `CRC_EN` and `CRC_FEED[1]` |
| `bit strobe, c`   | `c[1] ? cell0 : c[0]` | never |

`out`/`in` with the `pipe` bit set and a count other than 1 set `ERR` and
`HALT` (only single-bit shifts enter the pipe). On a strobe: the run unit
updates, CRC updates if fed, `LAST ← r`.

**CRC update** (serial Galois LFSR of width `W`): `fb = CRC[W−1] ^ r`;
`CRC ← ((CRC << 1) ^ (fb ? CRC_POLY : 0)) & mask(W)`.

**Run unit** (if `RUN_N ≠ 0`): `q` = qualifying (`r == RUN_MODE[0]` in
modes 0–1; `r == LAST` in modes 2–3). New count `c = q ? RUN + 1 : (mode ≥ 2 ? 1 : 0)`.
If `c == RUN_N`: `RUNHIT ← 1`, `RUN ← 0`; else `RUN ← c`.

### 7.2 Instructions

`bit` units: 0 `crc`: `c[0]` → `CRC ← CRC_INIT`; `c[1]` → `CRC_EN ← 0`;
`c[2]` → `CRC_EN ← 1` (wins over `c[1]`). 1 `run`: `c[0]` → `RUN ← 0`;
`c[1]` → `RUNHIT ← 0`. 2 `strobe`: as above. 3 `force`: `FORCE ← c[1:0]`.
Units 4–7: `ERR`, `HALT`.

`jmp run` is taken if `RUNHIT` and clears it. `jmp crcok`: `(CRC ^ CRC_RES) & mask(W) == 0`.
`jmp lut`: cell 0 output. `wait … lut i`: cell `i & 3` output.
`in lut, n` / `in crc, n` sources: `{Q-or-comb outputs of cells 3..0}` and
`CRC` zero-extended. Status bits `RUNHIT`, `CRCOK` are live.

`PHASE` toggles whenever a `tick … wait` completes.

### 7.3 LUT cells (v0.6: LUT3, 8 sources)

Cell `k` output `o_k = REG_k ? Q_k : f_k`, where `f_k = TT_k[{s2,s1,s0}]`
(8-bit truth table) and each `s` is the source picked by its 3-bit `SEL`:

| Sel | Source |
|---|---|
| 0 | **tx bit**: `v[0]` of a completing `out … pipe`, `c[0]` of a completing constant `bit strobe`; otherwise `LAST` |
| 1 | `LAST` |
| 2 | `PHASE` |
| 3 | pin `IN_BASE` (synchronised) |
| 4 | cell 0: `o_0` if `k > 0`, else `Q_0` |
| 5 | cell 1: `o_1` if `k > 1`, else `Q_1` |
| 6 | `FORCE[0]` |
| 7 | `FORCE[1]` |

`Q_k ← f_k` on every executed tick if `CE_k = 0`, or only on strobe ticks if
`CE_k = 1` ("executed tick" = not halted and not in a delay). Pin overrides
replace the engine's output data for pin `OVR.pin` with `Q_{OVR.cell}`
(override 1 wins over override 0 on the same pin); `ODR` itself is unchanged.

v0.5 had LUT4 cells over 16 sources. Layout runs showed the selectors were
the bulk of the pipe's area and routing congestion, and no protocol used the
extra sources, so v0.6 narrows them.
