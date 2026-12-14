/*
 * Copyright (c) 2026 Arya Upadhyay
 * SPDX-License-Identifier: Apache-2.0
 *
 * Host SPI slave, mode 0, oversampled by clk (HSCK <= clk/10).
 * Transaction: cmd (0x02 write / 0x03 read), addr hi, addr lo, data...
 * See docs/REGISTERS.md.
 */

`default_nettype none

module rosetta_host_spi (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        cs_n_in,
    input  wire        sck_in,
    input  wire        mosi_in,
    output wire        miso,
    // register bus
    output reg         bus_we,      // one-clock pulse
    output reg  [15:0] bus_waddr,
    output reg  [7:0]  bus_wdata,
    output wire [15:0] bus_raddr,   // address of the next byte to send
    input  wire [7:0]  bus_rdata,   // combinational read of bus_raddr
    output reg         bus_re,      // one-clock pulse: byte at bus_re_addr was clocked out
    output reg  [15:0] bus_re_addr
);
  localparam CMD_WRITE = 8'h02, CMD_READ = 8'h03;

  reg [1:0] cs_s;
  reg [2:0] sck_s;
  reg [1:0] mosi_s;
  always @(posedge clk) begin
    if (!rst_n) begin
      cs_s <= 2'b11; sck_s <= 3'b000; mosi_s <= 2'b00;
    end else begin
      cs_s <= {cs_s[0], cs_n_in};
      sck_s <= {sck_s[1:0], sck_in};
      mosi_s <= {mosi_s[0], mosi_in};
    end
  end
  wire cs_n     = cs_s[1];
  wire sck_rise = sck_s[1] & ~sck_s[2];
  wire sck_fall = ~sck_s[1] & sck_s[2];
  wire mosi     = mosi_s[1];

  reg [1:0]  phase;     // 0 cmd, 1 addr hi, 2 addr lo, 3 data
  reg [2:0]  bitcnt;
  reg [6:0]  sh;
  reg [7:0]  cmd, tx_sh;
  reg [15:0] addr;

  // Burst access to the FIFO ports: within engine data space (0x20xx), the
  // TX word (offsets 0-3) and RX word (4-7) windows wrap, so one transaction
  // can push or pop many words: 3 header bytes + 4 per word.
  wire        fifo_win  = (addr[15:8] == 8'h20) && !addr[3] && (addr[1:0] == 2'b11);
  wire [15:0] next_addr = fifo_win ? {addr[15:2], 2'b00} : addr + 16'd1;

  assign miso      = tx_sh[7];
  assign bus_raddr = addr;
  wire [7:0] byte_in = {sh, mosi};

  always @(posedge clk) begin
    bus_we <= 1'b0;
    bus_re <= 1'b0;
    if (!rst_n) begin
      phase <= 2'd0; bitcnt <= 3'd0; sh <= 7'd0; cmd <= 8'd0; tx_sh <= 8'd0; addr <= 16'd0;
      bus_waddr <= 16'd0; bus_wdata <= 8'd0; bus_re_addr <= 16'd0;
    end else if (cs_n) begin
      phase <= 2'd0; bitcnt <= 3'd0;
    end else begin
      if (sck_rise) begin
        if (bitcnt == 3'd0 && phase == 2'd3 && cmd == CMD_READ) begin
          bus_re <= 1'b1; bus_re_addr <= addr;
        end
        sh <= byte_in[6:0];
        bitcnt <= bitcnt + 3'd1;
        if (bitcnt == 3'd7) begin
          case (phase)
            2'd0: begin cmd <= byte_in; phase <= 2'd1; end
            2'd1: begin addr[15:8] <= byte_in; phase <= 2'd2; end
            2'd2: begin addr[7:0] <= byte_in; phase <= 2'd3; end
            default: begin
              if (cmd == CMD_WRITE) begin
                bus_we <= 1'b1; bus_waddr <= addr; bus_wdata <= byte_in;
              end
              addr <= next_addr;
            end
          endcase
        end
      end
      if (sck_fall) begin
        if (bitcnt == 3'd0) tx_sh <= (phase == 2'd3 && cmd == CMD_READ) ? bus_rdata : 8'd0;
        else                tx_sh <= {tx_sh[6:0], 1'b0};
      end
    end
  end
endmodule
