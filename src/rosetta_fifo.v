/*
 * Copyright (c) 2026 Arya Upadhyay
 * SPDX-License-Identifier: Apache-2.0
 *
 * Small synchronous FIFO. Push is ignored when full, pop when empty
 * (both judged on the state at the start of the cycle). Push and pop
 * in the same cycle are both honoured.
 */

`default_nettype none

module rosetta_fifo #(
    parameter WIDTH = 32,
    parameter DEPTH_LOG2 = 2
) (
    input  wire             clk,
    input  wire             rst_n,
    input  wire             push,
    input  wire [WIDTH-1:0] din,
    input  wire             pop,
    output wire [WIDTH-1:0] head,
    output wire             empty,
    output wire             full,
    output wire [DEPTH_LOG2:0] count
);
  localparam DEPTH = 1 << DEPTH_LOG2;

  reg [WIDTH-1:0]      mem [0:DEPTH-1];
  reg [DEPTH_LOG2-1:0] rd, wr;
  reg [DEPTH_LOG2:0]   cnt;

  assign empty = (cnt == 0);
  assign full  = (cnt == DEPTH);
  assign head  = empty ? {WIDTH{1'b0}} : mem[rd];   // never expose unwritten storage
  assign count = cnt;

  wire do_push = push && !full;
  wire do_pop  = pop && !empty;

  always @(posedge clk) begin
    if (!rst_n) begin
      rd <= 0; wr <= 0; cnt <= 0;
    end else begin
      if (do_push) begin mem[wr] <= din; wr <= wr + 1'b1; end
      if (do_pop)  rd <= rd + 1'b1;
      cnt <= cnt + {{DEPTH_LOG2{1'b0}}, do_push} - {{DEPTH_LOG2{1'b0}}, do_pop};
    end
  end
endmodule
