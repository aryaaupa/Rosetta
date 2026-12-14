# Rosetta host interface and register map — v0.5

## SPI protocol

SPI mode 0 (CPOL 0, CPHA 0), MSB first. Pins: `HCS_n` = `ui_in[0]`,
`HSCK` = `ui_in[1]`, `HMOSI` = `ui_in[2]`, `HMISO` = `uo_out[0]`,
`HIRQ` = `uo_out[1]` (active high). The port is oversampled by `clk`:
**`HSCK` must be at most `clk / 10`** (4.8 MHz at 48 MHz).

A transaction is `HCS_n` low, then:

| Byte | Meaning |
|---|---|
| 0 | command: `0x02` write, `0x03` read; anything else ignores the rest of the transaction |
| 1, 2 | 16-bit byte address, high byte first |
| 3… | data bytes; the address increments after every byte |

On reads, the byte at the current address is captured when its first bit
is clocked, so side effects (FIFO pops) happen only for bytes the host
actually clocks.

**FIFO bursts.** Inside engine data space the address does not run past a
FIFO word: after offset 0x03 it wraps to 0x00 and after 0x07 to 0x04. One
transaction can therefore push or pop any number of words at 4 bytes each
(plus the 3-byte header). Read the counts at offset 0x08 first.

## Address map

All registers are 8 bits wide. Multi-byte values are little-endian.
`e` = engine number 0–2 (`NUM_ENGINES` = 3).

### Instruction memory `0x0000–0x01FF`

Word `w` (0–127) is at `4w` (bits 7:0), `4w+1` (15:8), `4w+2` (19:16 in
bits 3:0). Byte `4w+3` is ignored. Write-only (reads return 0).

Memory is three banks of 32 words (0x0000–0x017F; bank 3 does not exist and reads as `0xF0000`): bank `b` = words `32b … 32b+31`. Each bank
has one owner engine (`BANK_OWNER`). An engine fetching from a bank it does
not own gets `0xF0000`, a reserved opcode, so it halts with `ERR`: a
misconfigured program fails loudly instead of running another engine's code.

### Engine configuration `0x1000 + 0x20·e`

| Offset | Field |
|---|---|
| 0x00–0x01 | `DIV` |
| 0x02 | bit 1:0 `SIDE_BITS`, 2 `OUT_RIGHT`, 3 `IN_RIGHT`, 4 `AUTOPULL`, 5 `AUTOPUSH` |
| 0x03 | `OUT_BASE` |
| 0x04 | `OUT_COUNT` (0–32) |
| 0x05 | `SET_BASE` |
| 0x06 | `SET_COUNT` (0–8) |
| 0x07 | `SIDE_BASE` |
| 0x08 | `IN_BASE` |
| 0x09 | `JMP_PIN` |
| 0x0A | `FLAG_SEL` |
| 0x0B | `PULL_THRESH` (0 = 32) |
| 0x0C | `PUSH_THRESH` (0 = 32) |
| 0x0D | `WRAP_BOTTOM` |
| 0x0E | `WRAP_TOP` |
| 0x0F | `START_PC` |
| 0x10–0x12 | `PIN_MASK` (P0–P18): pins this engine may drive |

Reset value of every field is 0, except `OUT_RIGHT` = 1.

### Bit-pipe configuration `0x1800 + 0x20·e`

Behaviour: docs/SEMANTICS.md §7. Write-only.

| Offset | Field |
|---|---|
| 0x00–0x01 | `CRC_POLY` |
| 0x02–0x03 | `CRC_INIT` |
| 0x04–0x05 | `CRC_RES` (value `jmp crcok` compares against) |
| 0x06 | bits 3:0 `CRC_W − 1` (reset 15), bits 5:4 `CRC_FEED` (bit 0 `out`, bit 1 `in`) |
| 0x07 | bits 3:0 `RUN_N` (0 = off), bits 5:4 `RUN_MODE` |
| 0x08 + 4k | cell k truth table, bits 7:0 |
| 0x09 + 4k | cell k truth table, bits 15:8 |
| 0x0A + 4k | cell k input selects 0 (bits 3:0) and 1 (bits 7:4) |
| 0x0B + 4k | cell k input selects 2 and 3 |
| 0x18 | bits 3:0 `REG` (cell output is its flip-flop), bits 7:4 `CE` (flip-flop clocks only on strobes) |
| 0x19 | override 0: bit 7 enable, bits 6:5 cell, bits 4:0 pin |
| 0x1A | override 1 (wins over override 0 on the same pin) |

### Engine data and status `0x2000 + 0x10·e`

| Offset | R/W | Meaning |
|---|---|---|
| 0x00–0x03 | W | TX FIFO word; writing 0x03 pushes `{b3, b2, b1, b0}` (ignored if full) |
| 0x04–0x07 | R | RX FIFO head; reading 0x07 pops (an empty FIFO reads 0) |
| 0x08 | R | bits 2:0 TX count, 6:4 RX count (FIFOs are 2 words deep) |
| 0x09 | R | engine `status` (SEMANTICS.md table E) |
| 0x0A | R | `PC` |
| 0x0B | R | `X` low byte |

### Global `0x3000`

| Offset | R/W | Meaning |
|---|---|---|
| 0x00 | RW | bits 3:0 engine `ENABLE` |
| 0x01 | W | bits 3:0: one-clock `RESTART` pulse to each engine whose bit is set |
| 0x02 | R | shared flags |
| 0x03 | W | set flags in mask |
| 0x04 | W | clear flags in mask |
| 0x05 | RW | open-drain enable for P0–P7 |
| 0x06 | RW | IRQ mask: `HIRQ = |(flags & mask)` |
| 0x07 | RW | `BANK_OWNER`: bits 2b+1:2b = owner of bank b. Reset `0xE4` (bank b → engine b) |
| 0x0E | R | version (`0x04`) |
| 0x0F | R | ID (`0x52`, "R") |

## Pins

| Pins | Pad | Notes |
|---|---|---|
| P0–P7 | `uio[0..7]` | bidirectional; push-pull, or open-drain if enabled (pin driven low when data is 0 and direction is output, released otherwise) |
| P8–P12 | `ui_in[3..7]` | inputs |
| P13–P18 | `uo_out[2..7]` | outputs; engines read back the driven value |

Output-only pins (P13–P18) are **low from reset until firmware drives
them**. Put active-low signals that must idle high (SPI `CS_n`, a UART TX
that must not send a break) on a bidirectional pin, which floats until its
direction is set, or accept the low period before the engine starts.

Firmware that enables an open-drain output must set the data to 1 before
setting the direction, otherwise the line dips low for one tick (on I2C,
that is a false START). `firmware/i2c_master.ros` shows the order.

All pin inputs pass through a 2-flop synchroniser. When several engines have
a pin in `PIN_MASK`, the highest-numbered engine drives it. A pin in no mask
is an input (bidirectional) or low (output-only).
