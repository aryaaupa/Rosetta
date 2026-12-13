/*
 * Copyright (c) 2026 Arya Upadhyay
 * SPDX-License-Identifier: Apache-2.0
 *
 * Rosetta: programmable protocol emulator (Jane Street / Tiny Tapeout IHP CMOS5L)
 * Placeholder top level. Holds every pin in a safe state until the engines land:
 *   - bidirectional pins are inputs (uio_oe = 0), so open-drain buses are never driven
 *   - outputs are low
 * See docs/ISA.md for the architecture being built.
 */

`default_nettype none

module tt_um_aryaaupa_rosetta (
    input  wire [7:0] ui_in,    // [0] HCS_n, [1] HSCK, [2] HMOSI, [7:3] P12..P8
    output wire [7:0] uo_out,   // [0] HMISO, [1] HIRQ, [7:2] P18..P13
    input  wire [7:0] uio_in,   // P7..P0 input path
    output wire [7:0] uio_out,  // P7..P0 output path
    output wire [7:0] uio_oe,   // P7..P0 output enable (1 = drive)
    input  wire       ena,
    input  wire       clk,
    input  wire       rst_n
);

  assign uo_out  = 8'h00;
  assign uio_out = 8'h00;
  assign uio_oe  = 8'h00;

  wire _unused = &{ena, clk, rst_n, ui_in, uio_in, 1'b0};

endmodule
