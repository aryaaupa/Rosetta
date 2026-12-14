/*
 * Copyright (c) 2026 Arya Upadhyay
 * SPDX-License-Identifier: Apache-2.0
 *
 * Rosetta: programmable protocol emulator (Jane Street / Tiny Tapeout IHP CMOS5L)
 * Chip top level, v0.4: host SPI, register file, banked instruction memory,
 * NUM_ENGINES I/O engines, TX/RX FIFOs, shared flags, pin multiplexer.
 * Architecture: docs/ISA.md. Semantics: docs/SEMANTICS.md. Registers: docs/REGISTERS.md.
 */

`default_nettype none

module tt_um_aryaaupa_rosetta #(
    parameter NUM_ENGINES = 2,     // one 32-word instruction bank per engine
    parameter FIFO_LOG2   = 1      // TX/RX FIFO depth = 2 words (area: see docs/ISA.md 8)
) (
    input  wire [7:0] ui_in,    // [0] HCS_n, [1] HSCK, [2] HMOSI, [7:3] P8..P12
    output wire [7:0] uo_out,   // [0] HMISO, [1] HIRQ, [7:2] P13..P18
    input  wire [7:0] uio_in,   // P0..P7 input path
    output wire [7:0] uio_out,  // P0..P7 output path
    output wire [7:0] uio_oe,   // P0..P7 output enable (1 = drive)
    input  wire       ena,
    input  wire       clk,
    input  wire       rst_n
);
  localparam N = NUM_ENGINES;
  localparam [7:0] VERSION = 8'h04, CHIP_ID = 8'h52;

  // ---------------------------------------------------------------- reset
  // Synchronise the release of reset (assert immediately, release on clk).
  reg [1:0] rst_sync;
  always @(posedge clk or negedge rst_n)
    if (!rst_n) rst_sync <= 2'b00; else rst_sync <= {rst_sync[0], 1'b1};
  wire rstn = rst_sync[1];

  // ---------------------------------------------------------------- host bus
  wire        bus_we, bus_re;
  wire [15:0] bus_waddr, bus_raddr, bus_re_addr;
  wire [7:0]  bus_wdata;
  reg  [7:0]  bus_rdata;
  wire        hmiso;

  rosetta_host_spi host (
    .clk(clk), .rst_n(rstn),
    .cs_n_in(ui_in[0]), .sck_in(ui_in[1]), .mosi_in(ui_in[2]), .miso(hmiso),
    .bus_we(bus_we), .bus_waddr(bus_waddr), .bus_wdata(bus_wdata),
    .bus_raddr(bus_raddr), .bus_rdata(bus_rdata),
    .bus_re(bus_re), .bus_re_addr(bus_re_addr)
  );

  wire wr_imem   = bus_we && bus_waddr[15:9] == 7'h00;
  wire wr_ecfg   = bus_we && bus_waddr[15:8] == 8'h10;            // 0x1000-0x10FF
  wire wr_edata  = bus_we && bus_waddr[15:8] == 8'h20;            // 0x2000-0x20FF
  wire wr_bpcfg  = bus_we && bus_waddr[15:8] == 8'h18;            // 0x1800-0x18FF bit pipe
  wire wr_global = bus_we && bus_waddr[15:4] == 12'h300;

  // ---------------------------------------------------------------- global regs
  reg  [3:0] g_enable, g_restart;
  reg  [7:0] g_od, g_irq_mask, g_bank_owner;
  reg  [7:0] flags;
  reg  [7:0] host_fset, host_fclr;

  always @(posedge clk) begin
    g_restart <= 4'd0; host_fset <= 8'd0; host_fclr <= 8'd0;
    if (!rstn) begin
      g_enable <= 4'd0; g_od <= 8'd0; g_irq_mask <= 8'd0; g_bank_owner <= 8'hE4;
    end else if (wr_global) begin
      case (bus_waddr[3:0])
        4'h0: g_enable     <= bus_wdata[3:0];
        4'h1: g_restart    <= bus_wdata[3:0];
        4'h3: host_fset    <= bus_wdata;
        4'h4: host_fclr    <= bus_wdata;
        4'h5: g_od         <= bus_wdata;
        4'h6: g_irq_mask   <= bus_wdata;
        4'h7: g_bank_owner <= bus_wdata;
        default: ;
      endcase
    end
  end

  // ---------------------------------------------------------------- instruction memory
  // NUM_ENGINES banks of 32 x 20 bits, one read port each, addressed by the owner.
  // Words in banks that do not exist read as 0xF0000 (reserved: halt + ERR).
  localparam WORDS = 32 * N;
  reg [19:0] imem [0:WORDS-1];
  always @(posedge clk) begin
    if (wr_imem && bus_waddr[8:2] < WORDS) begin
      case (bus_waddr[1:0])
        2'd0: imem[bus_waddr[8:2]][7:0]   <= bus_wdata;
        2'd1: imem[bus_waddr[8:2]][15:8]  <= bus_wdata;
        2'd2: imem[bus_waddr[8:2]][19:16] <= bus_wdata[3:0];
        default: ;
      endcase
    end
  end

  wire [6:0]  e_pc   [0:3];
  wire [19:0] bank_q [0:3];
  wire [19:0] e_instr[0:3];

  genvar b;
  generate
    for (b = 0; b < 4; b = b + 1) begin : g_bank
      if (b < N) begin : g_on
        wire [1:0] owner = g_bank_owner[2*b+1:2*b];
        wire [4:0] baddr = (owner < N) ? e_pc[owner][4:0] : 5'd0;
        assign bank_q[b] = imem[{b[1:0], baddr}];
      end else begin : g_off
        assign bank_q[b] = 20'hF0000;
      end
    end
  endgenerate

  // ---------------------------------------------------------------- pins
  // 2-flop synchroniser on all 19 protocol pins. P13..P18 read back the driven value.
  wire [18:0] pad_in;
  reg  [18:0] pin_s1, pin_s2;
  wire [18:0] drv_out, drv_oe;
  assign pad_in = {drv_out[18:13], ui_in[7:3], uio_in};
  always @(posedge clk) begin
    if (!rstn) begin pin_s1 <= 19'd0; pin_s2 <= 19'd0; end
    else begin pin_s1 <= pad_in; pin_s2 <= pin_s1; end
  end

  // ---------------------------------------------------------------- engines
  wire [31:0] e_pins_out [0:3];
  wire [31:0] e_pins_oe  [0:3];
  wire [7:0]  e_fset [0:3];
  wire [7:0]  e_fclr [0:3];
  wire [7:0]  e_status [0:3];
  wire [15:0] e_x [0:3];
  wire [18:0] e_mask [0:3];
  wire [2:0]  e_txcnt [0:3];
  wire [2:0]  e_rxcnt [0:3];
  wire [31:0] e_rxhead [0:3];

  genvar e;
  generate
    for (e = 0; e < 4; e = e + 1) begin : g_eng
      if (e < N) begin : g_on
        // ---- configuration registers
        reg [15:0] div;
        reg [7:0]  r02;
        reg [4:0]  out_base, set_base, side_base, in_base, jmp_pin, pull_thr, push_thr;
        reg [5:0]  out_count;
        reg [3:0]  set_count;
        reg [2:0]  flag_sel;
        reg [6:0]  wrap_bottom, wrap_top, start_pc;
        reg [18:0] pin_mask;
        reg [23:0] tx_stage;
        // bit-pipe configuration: 23 bytes, see docs/REGISTERS.md
        reg [183:0] bp;
        wire sel_bp = wr_bpcfg && bus_waddr[7:5] == e;
        genvar bb;
        for (bb = 0; bb < 23; bb = bb + 1) begin : g_bpbyte     // one enable per byte
          always @(posedge clk) begin
            if (!rstn) bp[8*bb +: 8] <= (bb == 6) ? 8'h0F : 8'h00;  // CRC width 16 by default
            else if (sel_bp && bus_waddr[4:0] == bb) bp[8*bb +: 8] <= bus_wdata;
          end
        end
        wire sel_cfg  = wr_ecfg  && bus_waddr[7:5] == e;
        wire sel_data = wr_edata && bus_waddr[7:4] == e;
        always @(posedge clk) begin
          if (!rstn) begin
            div <= 16'd0; r02 <= 8'h04; out_base <= 5'd0; out_count <= 6'd0;
            set_base <= 5'd0; set_count <= 4'd0; side_base <= 5'd0; in_base <= 5'd0;
            jmp_pin <= 5'd0; flag_sel <= 3'd0; pull_thr <= 5'd0; push_thr <= 5'd0;
            wrap_bottom <= 7'd0; wrap_top <= 7'd0; start_pc <= 7'd0; pin_mask <= 19'd0;
            tx_stage <= 24'd0;
          end else begin
            if (sel_cfg) case (bus_waddr[4:0])
              5'h00: div[7:0]    <= bus_wdata;
              5'h01: div[15:8]   <= bus_wdata;
              5'h02: r02         <= bus_wdata;
              5'h03: out_base    <= bus_wdata[4:0];
              5'h04: out_count   <= (bus_wdata > 8'd32) ? 6'd32 : bus_wdata[5:0];
              5'h05: set_base    <= bus_wdata[4:0];
              5'h06: set_count   <= (bus_wdata > 8'd8) ? 4'd8 : bus_wdata[3:0];
              5'h07: side_base   <= bus_wdata[4:0];
              5'h08: in_base     <= bus_wdata[4:0];
              5'h09: jmp_pin     <= bus_wdata[4:0];
              5'h0A: flag_sel    <= bus_wdata[2:0];
              5'h0B: pull_thr    <= bus_wdata[4:0];
              5'h0C: push_thr    <= bus_wdata[4:0];
              5'h0D: wrap_bottom <= bus_wdata[6:0];
              5'h0E: wrap_top    <= bus_wdata[6:0];
              5'h0F: start_pc    <= bus_wdata[6:0];
              5'h10: pin_mask[7:0]   <= bus_wdata;
              5'h11: pin_mask[15:8]  <= bus_wdata;
              5'h12: pin_mask[18:16] <= bus_wdata[2:0];
              default: ;
            endcase
            if (sel_data) case (bus_waddr[3:0])
              4'h0: tx_stage[7:0]   <= bus_wdata;
              4'h1: tx_stage[15:8]  <= bus_wdata;
              4'h2: tx_stage[23:16] <= bus_wdata;
              default: ;
            endcase
          end
        end
        assign e_mask[e] = pin_mask;

        // ---- FIFOs
        wire host_push = sel_data && bus_waddr[3:0] == 4'h3;
        wire host_pop  = bus_re && bus_re_addr[15:4] == (12'h200 + e) && bus_re_addr[3:0] == 4'h7;
        wire        tx_empty, tx_full, rx_empty, rx_full, tx_pop, rx_push;
        wire [31:0] tx_head, rx_data;
        wire [FIFO_LOG2:0] txc, rxc;
        assign e_txcnt[e] = {{(2-FIFO_LOG2){1'b0}}, txc};
        assign e_rxcnt[e] = {{(2-FIFO_LOG2){1'b0}}, rxc};
        rosetta_fifo #(.DEPTH_LOG2(FIFO_LOG2)) txf (.clk(clk), .rst_n(rstn), .push(host_push), .din({bus_wdata, tx_stage}),
                          .pop(tx_pop), .head(tx_head), .empty(tx_empty), .full(tx_full),
                          .count(txc));
        rosetta_fifo #(.DEPTH_LOG2(FIFO_LOG2)) rxf (.clk(clk), .rst_n(rstn), .push(rx_push), .din(rx_data),
                          .pop(host_pop), .head(e_rxhead[e]), .empty(rx_empty), .full(rx_full),
                          .count(rxc));

        // ---- instruction fetch: from the bank, only if this engine owns it
        wire [1:0] bank = e_pc[e][6:5];
        assign e_instr[e] = (g_bank_owner[2*bank +: 2] == e) ? bank_q[bank] : 20'hF0000;

        rosetta_engine eng (
          .clk(clk), .rst_n(rstn),
          .cfg_enable(g_enable[e]), .cfg_restart(g_restart[e]), .cfg_div(div),
          .cfg_side_bits(r02[1:0]), .cfg_out_base(out_base), .cfg_out_count(out_count),
          .cfg_set_base(set_base), .cfg_set_count(set_count), .cfg_side_base(side_base),
          .cfg_in_base(in_base), .cfg_jmp_pin(jmp_pin), .cfg_flag_sel(flag_sel),
          .cfg_out_right(r02[2]), .cfg_in_right(r02[3]),
          .cfg_autopull(r02[4]), .cfg_autopush(r02[5]),
          .cfg_pull_thresh(pull_thr), .cfg_push_thresh(push_thr),
          .cfg_wrap_bottom(wrap_bottom), .cfg_wrap_top(wrap_top),
          .cfg_start_pc(start_pc), .cfg_engine_id(e[1:0]),
          .cfg_crc_poly(bp[15:0]), .cfg_crc_init(bp[31:16]), .cfg_crc_res(bp[47:32]),
          .cfg_crc_wm1(bp[51:48]), .cfg_crc_feed(bp[53:52]),
          .cfg_run_n(bp[59:56]), .cfg_run_mode(bp[61:60]),
          // bytes 0x08-0x0B: cell truth tables; 0x0C+2k: {sel1,sel0}, 0x0D+2k: sel2
          .cfg_cell_tt(bp[95:64]),
          .cfg_cell_sel({bp[154:152], bp[149:144], bp[138:136], bp[133:128],   // cells 3, 2
                         bp[122:120], bp[117:112], bp[106:104], bp[101:96]}),  // cells 1, 0
          .cfg_cell_reg(bp[163:160]), .cfg_cell_ce(bp[167:164]),
          .cfg_ovr0(bp[175:168]), .cfg_ovr1(bp[183:176]),
          .imem_addr(e_pc[e]), .imem_data(e_instr[e]),
          .pins_in({13'd0, pin_s2}), .pins_out(e_pins_out[e]), .pins_oe(e_pins_oe[e]),
          .flags(flags), .flag_set(e_fset[e]), .flag_clr(e_fclr[e]),
          .tx_empty(tx_empty), .tx_data(tx_head), .tx_pop(tx_pop),
          .rx_full(rx_full), .rx_push(rx_push), .rx_data(rx_data),
          .dbg_pc(), .dbg_x(e_x[e]), .dbg_y(), .dbg_isr(), .dbg_osr(), .dbg_isrc(), .dbg_osrc(),
          .dbg_now(), .dbg_dl(), .dbg_dcnt(), .dbg_status(e_status[e]), .dbg_crc(), .dbg_run(), .dbg_q()
        );
      end else begin : g_off
        assign e_pc[e] = 7'd0;      assign e_instr[e] = 20'd0;
        assign e_pins_out[e] = 32'd0; assign e_pins_oe[e] = 32'd0;
        assign e_fset[e] = 8'd0;    assign e_fclr[e] = 8'd0;
        assign e_status[e] = 8'd0;  assign e_x[e] = 16'd0;  assign e_mask[e] = 19'd0;
        assign e_txcnt[e] = 3'd0;   assign e_rxcnt[e] = 3'd0; assign e_rxhead[e] = 32'd0;
      end
    end
  endgenerate

  // ---------------------------------------------------------------- shared flags
  always @(posedge clk) begin
    if (!rstn) flags <= 8'd0;
    else flags <= (flags & ~(e_fclr[0] | e_fclr[1] | e_fclr[2] | e_fclr[3] | host_fclr))
                  | e_fset[0] | e_fset[1] | e_fset[2] | e_fset[3] | host_fset;
  end

  // ---------------------------------------------------------------- pin multiplexer
  // Highest-numbered engine whose PIN_MASK includes the pin drives it.
  genvar p;
  generate
    for (p = 0; p < 19; p = p + 1) begin : g_pin
      assign drv_out[p] = e_mask[3][p] ? e_pins_out[3][p] :
                          e_mask[2][p] ? e_pins_out[2][p] :
                          e_mask[1][p] ? e_pins_out[1][p] :
                          e_mask[0][p] ? e_pins_out[0][p] : 1'b0;
      assign drv_oe[p]  = e_mask[3][p] ? e_pins_oe[3][p] :
                          e_mask[2][p] ? e_pins_oe[2][p] :
                          e_mask[1][p] ? e_pins_oe[1][p] :
                          e_mask[0][p] ? e_pins_oe[0][p] : 1'b0;
    end
  endgenerate

  // Open-drain on P0..P7: drive low when data is 0 and direction is output.
  assign uio_out = drv_out[7:0] & ~g_od;
  assign uio_oe  = (drv_oe[7:0] & ~g_od) | (drv_oe[7:0] & ~drv_out[7:0] & g_od);
  assign uo_out  = {drv_out[18:13], |(flags & g_irq_mask), hmiso};

  // ---------------------------------------------------------------- host read mux
  wire [1:0] re = bus_raddr[5:4];
  always @* begin
    bus_rdata = 8'd0;
    if (bus_raddr[15:6] == 10'h080) begin          // 0x2000-0x203F engine data
      case (bus_raddr[3:0])
        4'h4: bus_rdata = e_rxhead[re][7:0];
        4'h5: bus_rdata = e_rxhead[re][15:8];
        4'h6: bus_rdata = e_rxhead[re][23:16];
        4'h7: bus_rdata = e_rxhead[re][31:24];
        4'h8: bus_rdata = {1'b0, e_rxcnt[re], 1'b0, e_txcnt[re]};
        4'h9: bus_rdata = e_status[re];
        4'hA: bus_rdata = {1'b0, e_pc[re]};
        4'hB: bus_rdata = e_x[re][7:0];
        default: ;
      endcase
    end else if (bus_raddr[15:4] == 12'h300) begin
      case (bus_raddr[3:0])
        4'h0: bus_rdata = {4'd0, g_enable};
        4'h2: bus_rdata = flags;
        4'h5: bus_rdata = g_od;
        4'h6: bus_rdata = g_irq_mask;
        4'h7: bus_rdata = g_bank_owner;
        4'hE: bus_rdata = VERSION;
        4'hF: bus_rdata = CHIP_ID;
        default: ;
      endcase
    end
  end

  wire _unused = &{ena, bus_waddr[15:0], 1'b0};
endmodule
