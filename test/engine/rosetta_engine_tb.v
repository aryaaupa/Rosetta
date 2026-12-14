/*
 * Engine-level test wrapper: 2-flop input synchroniser, one engine,
 * writable instruction memory, TX/RX FIFOs, 8 shared flags.
 * Modelled by tools/rosetta/model.py:EngineHarness.
 */
`default_nettype none
`timescale 1ns / 1ps

module rosetta_engine_tb (
    input  wire        clk,
    input  wire        rst_n,
    // config
    input  wire        cfg_enable,
    input  wire        cfg_restart,
    input  wire [15:0] cfg_div,
    input  wire [1:0]  cfg_side_bits,
    input  wire [4:0]  cfg_out_base,
    input  wire [5:0]  cfg_out_count,
    input  wire [4:0]  cfg_set_base,
    input  wire [3:0]  cfg_set_count,
    input  wire [4:0]  cfg_side_base,
    input  wire [4:0]  cfg_in_base,
    input  wire [4:0]  cfg_jmp_pin,
    input  wire [2:0]  cfg_flag_sel,
    input  wire        cfg_out_right,
    input  wire        cfg_in_right,
    input  wire        cfg_autopull,
    input  wire        cfg_autopush,
    input  wire [4:0]  cfg_pull_thresh,
    input  wire [4:0]  cfg_push_thresh,
    input  wire [6:0]  cfg_wrap_bottom,
    input  wire [6:0]  cfg_wrap_top,
    input  wire [6:0]  cfg_start_pc,
    input  wire [1:0]  cfg_engine_id,
    input  wire [15:0] cfg_crc_poly,
    input  wire [15:0] cfg_crc_init,
    input  wire [15:0] cfg_crc_res,
    input  wire [3:0]  cfg_crc_wm1,
    input  wire [1:0]  cfg_crc_feed,
    input  wire [3:0]  cfg_run_n,
    input  wire [1:0]  cfg_run_mode,
    input  wire [63:0] cfg_cell_tt,
    input  wire [63:0] cfg_cell_sel,
    input  wire [3:0]  cfg_cell_reg,
    input  wire [3:0]  cfg_cell_ce,
    input  wire [7:0]  cfg_ovr0,
    input  wire [7:0]  cfg_ovr1,
    // instruction memory write port
    input  wire        imem_we,
    input  wire [6:0]  imem_waddr,
    input  wire [19:0] imem_wdata,
    // host side of FIFOs and flags
    input  wire        host_tx_push,
    input  wire [31:0] host_tx_data,
    input  wire        host_rx_pop,
    output wire [31:0] host_rx_head,
    output wire        host_rx_empty,
    output wire [2:0]  host_tx_count,
    input  wire [7:0]  host_fset,
    input  wire [7:0]  host_fclr,
    output reg  [7:0]  flags,
    // pads
    input  wire [18:0] pads_in,
    output wire [18:0] pads_out,
    output wire [18:0] pads_oe,
    // debug
    output wire [6:0]  dbg_pc,
    output wire [15:0] dbg_x,
    output wire [15:0] dbg_y,
    output wire [31:0] dbg_isr,
    output wire [31:0] dbg_osr,
    output wire [5:0]  dbg_isrc,
    output wire [5:0]  dbg_osrc,
    output wire [15:0] dbg_now,
    output wire [15:0] dbg_dl,
    output wire [4:0]  dbg_dcnt,
    output wire [7:0]  dbg_status,
    output wire [15:0] dbg_crc,
    output wire [3:0]  dbg_run,
    output wire [3:0]  dbg_q
);
  reg [19:0] imem [0:127];
  wire [6:0] imem_addr;
  always @(posedge clk) if (imem_we) imem[imem_waddr] <= imem_wdata;

  reg [18:0] sync1, sync2;
  always @(posedge clk) begin
    if (!rst_n) begin sync1 <= 0; sync2 <= 0; end
    else begin sync1 <= pads_in; sync2 <= sync1; end
  end

  wire        tx_empty, tx_full, rx_empty, rx_full, tx_pop, rx_push;
  wire [31:0] tx_head, rx_data, pins_out, pins_oe;
  wire [7:0]  fset, fclr;

  rosetta_fifo txf (.clk(clk), .rst_n(rst_n), .push(host_tx_push), .din(host_tx_data),
                    .pop(tx_pop), .head(tx_head), .empty(tx_empty), .full(tx_full), .count(host_tx_count));
  rosetta_fifo rxf (.clk(clk), .rst_n(rst_n), .push(rx_push), .din(rx_data),
                    .pop(host_rx_pop), .head(host_rx_head), .empty(rx_empty), .full(rx_full), .count());
  assign host_rx_empty = rx_empty;

  always @(posedge clk) begin
    if (!rst_n) flags <= 8'd0;
    else        flags <= (flags & ~(fclr | host_fclr)) | fset | host_fset;
  end

  assign pads_out = pins_out[18:0];
  assign pads_oe  = pins_oe[18:0];

  rosetta_engine eng (
    .clk(clk), .rst_n(rst_n),
    .cfg_enable(cfg_enable), .cfg_restart(cfg_restart), .cfg_div(cfg_div),
    .cfg_side_bits(cfg_side_bits), .cfg_out_base(cfg_out_base), .cfg_out_count(cfg_out_count),
    .cfg_set_base(cfg_set_base), .cfg_set_count(cfg_set_count), .cfg_side_base(cfg_side_base),
    .cfg_in_base(cfg_in_base), .cfg_jmp_pin(cfg_jmp_pin), .cfg_flag_sel(cfg_flag_sel),
    .cfg_out_right(cfg_out_right), .cfg_in_right(cfg_in_right),
    .cfg_autopull(cfg_autopull), .cfg_autopush(cfg_autopush),
    .cfg_pull_thresh(cfg_pull_thresh), .cfg_push_thresh(cfg_push_thresh),
    .cfg_wrap_bottom(cfg_wrap_bottom), .cfg_wrap_top(cfg_wrap_top),
    .cfg_start_pc(cfg_start_pc), .cfg_engine_id(cfg_engine_id),
    .cfg_crc_poly(cfg_crc_poly), .cfg_crc_init(cfg_crc_init), .cfg_crc_res(cfg_crc_res),
    .cfg_crc_wm1(cfg_crc_wm1), .cfg_crc_feed(cfg_crc_feed), .cfg_run_n(cfg_run_n),
    .cfg_run_mode(cfg_run_mode), .cfg_cell_tt(cfg_cell_tt), .cfg_cell_sel(cfg_cell_sel),
    .cfg_cell_reg(cfg_cell_reg), .cfg_cell_ce(cfg_cell_ce), .cfg_ovr0(cfg_ovr0), .cfg_ovr1(cfg_ovr1),
    .imem_addr(imem_addr), .imem_data(imem[imem_addr]),
    .pins_in({13'd0, sync2}), .pins_out(pins_out), .pins_oe(pins_oe),
    .flags(flags), .flag_set(fset), .flag_clr(fclr),
    .tx_empty(tx_empty), .tx_data(tx_head), .tx_pop(tx_pop),
    .rx_full(rx_full), .rx_push(rx_push), .rx_data(rx_data),
    .dbg_pc(dbg_pc), .dbg_x(dbg_x), .dbg_y(dbg_y), .dbg_isr(dbg_isr), .dbg_osr(dbg_osr),
    .dbg_isrc(dbg_isrc), .dbg_osrc(dbg_osrc), .dbg_now(dbg_now), .dbg_dl(dbg_dl),
    .dbg_dcnt(dbg_dcnt), .dbg_status(dbg_status),
    .dbg_crc(dbg_crc), .dbg_run(dbg_run), .dbg_q(dbg_q)
  );

  initial begin
    $dumpfile("engine.fst");
    $dumpvars(0, rosetta_engine_tb);
  end
endmodule
