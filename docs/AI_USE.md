# AI tool use log

The competition asks entrants to describe any AI use. Each entry: date, tool, what it did, how it was checked.

| Date | Tool | Contribution | Human review |
|---|---|---|---|
| 2026-12-13 | Claude | Competition research and survey of public rival entries; repo setup from the TT IHP template; ISA draft v0.1; placeholder top and reset test | Arya to review ISA draft |
| 2026-12-13 | Claude | ISA v0.3 semantics, assembler, golden model, engine RTL, UART firmware, lockstep/sigrok/mutation test harness | Bugs found by tests were diagnosed from waveforms/replays; Arya to review |
| 2026-12-13 | Claude | Chip top level, host SPI, register map, UART RX/SPI/I2C firmware and emulated-device tests; area analysis (per-instruction ablation) and datapath sharing | CI logs read for every failure; area numbers from the real LibreLane run |
