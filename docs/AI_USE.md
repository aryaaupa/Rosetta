# AI tool use log

The competition asks entrants to describe any AI use. Each entry: date, tool, what it did, how it was checked.

| Date | Tool | Contribution | Human review |
|---|---|---|---|
| 2026-12-13 | Claude | Competition research and survey of public rival entries; repo setup from the TT IHP template; ISA draft v0.1; placeholder top and reset test | Arya to review ISA draft |
| 2026-12-13 | Claude | ISA v0.3 semantics, assembler, golden model, engine RTL, UART firmware, lockstep/sigrok/mutation test harness | Bugs found by tests were diagnosed from waveforms/replays; Arya to review |
| 2026-12-13 | Claude | Chip top level, host SPI, register map, UART RX/SPI/I2C firmware and emulated-device tests; area analysis (per-instruction ablation) and datapath sharing | CI logs read for every failure; area numbers from the real LibreLane run |
| 2026-12-13 | OpenAI Codex | Reproduced and fixed assembler input/layout errors, false-positive mutation scoring, and make -C path resolution; added tooling regressions/CI and corrected current-build metadata | Automated tests and RTL/protocol simulations run; author review pending. GDS/timing closure not verified by this change |
| 2026-12-14 | Claude | Bit pipe (CRC/run/LUT cells/overrides) in RTL, model and semantics; USB low-speed TX firmware + sigrok test; 2-word FIFO baseline and SPI bursts; layout-log analysis | Lockstep vs model, 16 planted bugs, negative CRC check; layout numbers from LibreLane logs |
| 2026-12-14 | Claude | Layout-log analysis (routing congestion, 6 h limit); bit pipe narrowed to LUT3/8 sources; config-write rewrite; Yosys loop fix | Same lockstep, chip and mutation suites re-run on every change |
| 2026-12-14 | Claude | Formal safety properties (SymbiYosys k-induction) with planted-bug check; JTAG post-freeze firmware | Proof checked to fail on three planted bugs |
| 2026-12-14 | Claude | Engine count decision (2 engines with bit pipes) from layout failure analysis; RTL freeze; final write-up numbers | Layout, precheck and gate-level results from CI logs |
| 2026-12-15 | ChatGPT (OpenAI) | Simplified README and project write-up; removed Claude-specific editor configuration; corrected stale documentation and metadata against the frozen design | Documentation-only changes; author review pending. No new RTL, simulation or layout results claimed. |
| 2026-12-15 | ChatGPT (OpenAI) | Investigated Actions logs; added model-based NRZI benchmark, software baseline, experimental raw NRZI receiver and model tests; prepared demo and submission verification checklist | Read prior CI logs and inspected assembler/model source; new code has not yet been executed against the repository; author review and CI pending. Frozen RTL unchanged. |
