# Rosetta: one chip, different protocols

Arya Upadhyay · Jane Street × Tiny Tapeout protocol emulator ASIC competition  
IHP 130 nm SG13CMOS5L · 8 × 4 tiles

## Why Rosetta?

The question I wanted to explore with Rosetta was pretty simple: how much of a communication protocol actually needs to be built into hardware?

Programmable I/O already lets you change the program that controls the pins. The problem is that protocols like USB and CAN also need things like line encoding, bit stuffing and CRC checks. Doing all of that in firmware can take too many cycles, but adding a separate hardware block for every protocol defeats the purpose.

Rosetta is an attempt to sit somewhere in between. It has two independent I/O engines, each with its own small programmable bit pipe. The engines handle timing and instructions, while the bit pipe handles some of the repetitive bit-level work. The goal is to support a new protocol by changing firmware and configuration instead of redesigning the chip.

## 1. How it works

```mermaid
flowchart LR
  Host[Host microcontroller] <-->|SPI| Reg[Registers and program memory]
  Reg --> E0[Engine 0 + bit pipe]
  Reg --> E1[Engine 1 + bit pipe]
  E0 <--> FIFO[TX/RX FIFOs]
  E1 <--> FIFO
  FIFO <--> Host
  E0 <--> Pins[Pin mux and 19 protocol pins]
  E1 <--> Pins
```

| Part | What it does |
|---|---|
| Two I/O engines | Execute 11 instructions, with a program counter, two 16-bit working registers, 32-bit shift registers and a 16-bit timer/deadline |
| Program memory | Two banks of 32 × 20-bit instructions, implemented with flip-flops; bank ownership is configurable |
| Bit pipe | Configurable CRC/LFSR, run-length detection and four LUT3 cells per engine |
| Host interface | SPI slave with byte-addressed registers and burst access to two-word TX/RX FIFOs |
| Pins | 8 bidirectional, 5 input and 6 output pins; inputs are synchronized, and the higher-numbered engine wins a shared output |

### Timing

Rather than counting how many cycles a particular path through the program takes, Rosetta uses an absolute deadline. The `tick` instruction updates the deadline register (`DL`). If it waits, the next instruction executes when `NOW == DL`.

This is useful because branches can take different amounts of time without changing when the next bit needs to go out, provided the program finishes before its deadline. It also allows fractional bit rates. For example, at 48 MHz, a 115200-baud signal can use intervals of 417, 417 and 416 ticks in rotation.

If the program misses a deadline, the engine sets a `LATE` flag that the host can read. That flag was useful during USB firmware bring-up: it exposed two cases where the deadline was being reset too late.

### The bit pipe

Each engine has three types of configurable logic:

- A CRC/LFSR with a polynomial up to 16 bits and configurable initial and check values.
- A run-length detector that counts zeros, ones or consecutive equal bits and raises `RUNHIT` at the configured length (up to 15).
- Four LUT3 cells. Each has three inputs selected from eight possible signals and an optional flip-flop. Two pin overrides can drive pins directly from cell state.

The LUT inputs include the current TX bit, the previous bit, a phase signal, a synchronized pin, cells 0 and 1, and two software-controlled force bits. Combinational connections only go from lower-numbered cells to higher-numbered cells; other cell references use registered state. This prevents combinational loops.

Here is how the same hardware can be configured for USB and CAN:

| Function | Configuration |
|---|---|
| USB NRZI | Cell 0 toggles its state when the incoming bit is 0: `q' = bit ? q : !q` |
| USB D+/D− and SE0 | Cells 1 and 2 generate opposite outputs, or both low using force0 |
| USB bit stuffing | Count six consecutive 1s |
| USB CRC16 | Polynomial 0x8005, initial value 0xFFFF |
| CAN bit stuffing | Count five equal bits; use cell 0 to select the stuff-bit polarity |
| CAN CRC-15 | Polynomial 0x4599, width 15 |

The [ISA](ISA.md), [execution semantics](SEMANTICS.md) and [register map](REGISTERS.md) contain the lower-level details.

## 2. What has been tested?

All of these tests run on the full chip in simulation through the SPI host interface. The protocol tests use independent decoders or emulated devices rather than just checking that the firmware runs.

| Protocol | What was tested |
|---|---|
| [UART TX](../firmware/uart_tx.ros) | Both engines transmitting at different rates; sigrok decoding and bit timing |
| [UART RX](../firmware/uart_rx.ros) | ±2% baud error and dropping frames with invalid stop bits |
| [SPI](../firmware/spi_master.ros) | Mode 0, transmit and receive against an emulated slave |
| [I2C](../firmware/i2c_master.ros) | ACK/NACK, repeated START and clock stretching |
| [USB low-speed TX](../firmware/usb_ls_tx.ros) | DATA0 packets with stuffing and CRC16, plus ACK; sigrok USB decoding |
| [CAN TX](../firmware/can_tx.ros) | CAN 2.0A, bit stuffing and CRC-15; independent encoder and sigrok |

The RTL was then frozen at the Git tag `rtl-freeze`. Three more protocols were added without changing the Verilog:

| Protocol | What was tested |
|---|---|
| [WS2812](../firmware/ws2812.ros) | 800 kHz signalling and clock-exact pulse widths |
| [1-Wire](../firmware/onewire.ros) | Reset, presence and READ ROM from an emulated device with CRC-8 |
| [JTAG](../firmware/jtag.ros) | Reading IDCODE through an emulated IEEE 1149.1 TAP state machine |

To check the firmware-only claim against the frozen RTL:

```sh
git diff --stat rtl-freeze -- src/
```

This was an important part of the project because the point of Rosetta is not just to support a list of protocols. It is to see whether the hardware can support protocols that are added later.

## 3. Verification

A Python reference model and the Verilog implementation use the same written [semantics](SEMANTICS.md), but are separate implementations. The tests compare their architectural registers on every clock.

- **Random testing:** 200 constrained-random programs, each running for 1,000 cycles, including random bit-pipe configurations.
- **Mutation testing:** 16 deliberately introduced RTL bugs (five in the bit pipe); all 16 were detected. A mutation only counts when an assertion fails against a passing baseline, not when the tools fail.
- **Protocol decoding:** sigrok and emulated devices check the actual bit streams. A negative USB test with an incorrect CRC polynomial produces a CRC16 error.
- **Formal verification:** SymbiYosys and Z3 were used to prove engine safety properties with k-induction. These cover FIFO overflow/underflow, invalid pin drives (P19–P31), shift-counter bounds, halted state and waiting until the deadline. Three planted bugs were also used to check the proofs.
- **Gate-level simulation:** the same top-level protocol tests passed on the hardened netlist according to the frozen-build results.

Some of the more interesting issues the tests exposed:

| Issue | How it was found |
|---|---|
| Shift counter overflow (32 + 32 wrapped to 0) | Random RTL/model comparison |
| Incorrect simultaneous FIFO push/pop ordering in the model | Random testing |
| LUT cells seeing state from earlier in the same tick in the model | Random testing |
| Missing coverage of input edge polarity | Mutation testing |
| I2C driver enabling before SDA was raised, causing a false START | Emulated slave |
| Two late USB deadlines | `LATE` flag |
| USB startup glitch caused by incorrect NRZI reset state | sigrok USB decoder |
| Reserved CAN identifier 0x7FF used in a test | sigrok CAN decoder |
| FIFO exposing unwritten storage after a burst read | Simulation unknown values (X) |

The [test instructions](../test/README.md) explain how to reproduce the checks.

## 4. Getting the design to fit

The first version had four engines. It did not fit comfortably in the available area, so the design went through several iterations.

| Version | Result |
|---|---|
| Four engines, four-word FIFOs | 1.105 mm² of cells in approximately 1.22 mm² of core area; global placement failed |
| Three engines, two-word FIFOs | Around 52% utilization; DRC, LVS and antenna checks passed before the bit-pipe expansion |
| First bit-pipe implementation | 0.80 mm² synthesized area; variable part-select configuration writes alone cost about 2,000 gates |
| Larger bit pipe at 70% placement density | 41,864 initial routing violations; routing took four hours and the full run reached CI's six-hour limit |
| Three engines with revised LUT3 bit pipes | 60.8% utilization after resizing; detailed routing failed |
| Two engines with LUT3 bit pipes (frozen design) | 21.4k gates, 41.4% utilization, zero final detailed-routing violations; DRC, LVS, antenna and gate-level checks passed |

Area measurements also led to sharing the adder, source multiplexer and shifters across instructions. An earlier LUT4 design with 16 possible input sources cost 36% more area than the engine core it served. The extra choices were not used by the tested protocols, so the design moved to LUT3 cells with eight sources.

The trade-off was keeping the programmable bit pipe and dropping the third engine, rather than keeping more engines with less flexible logic.

### Final layout results

| Measurement | Result |
|---|---|
| Slow corner (1.08 V, 125 °C) | 39.1 MHz maximum from post-route STA |
| Typical corner (1.2 V, 25 °C) | 61.9 MHz |
| Fast corner | 94.7 MHz |
| Sign-off frequency | 33 MHz, no setup or hold violations |
| Complete layout flow | 2 h 17 min |

The firmware uses ticks rather than a fixed clock rate, so the timing divisors can be recalculated. For example, USB low-speed uses 22 ticks per bit at 33 MHz. A 48 MHz demo clock is expected to be within the typical-corner estimate, but has not been demonstrated on fabricated silicon.

## 5. What is still missing?

USB and CAN are currently transmit-only. I also left 10BASE-T out of this version because of the clock and oscillator precision it requires. The SPI host clock is limited to clk/10, so continuous streams depend on keeping the two-word FIFOs fed. Output-only pins reset low; protocols that need an idle-high output should use the bidirectional pins as documented.

The current results are from simulation, formal verification and the layout flow. Actual silicon and external-device testing are still needed.

## AI use

Claude and OpenAI tools assisted with research, implementation, debugging, testing and editing the documentation. The [AI use log](AI_USE.md) records the contributions and review status. The results above are drawn from the repository's existing tests and layout reports.
