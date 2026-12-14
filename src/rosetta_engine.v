/*
 * Copyright (c) 2026 Arya Upadhyay
 * SPDX-License-Identifier: Apache-2.0
 *
 * Rosetta I/O engine, v0.3. Implements docs/SEMANTICS.md.
 * One instruction per engine tick; all state changes only on ticks.
 * The bit pipe (CRC, run-length, LUT cells) arrives in v0.4.
 */

`default_nettype none

module rosetta_engine (
    input  wire        clk,
    input  wire        rst_n,

    // configuration (held stable by the host while running)
    input  wire        cfg_enable,
    input  wire        cfg_restart,     // one-clock pulse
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
    input  wire [4:0]  cfg_pull_thresh, // 0 = 32
    input  wire [4:0]  cfg_push_thresh, // 0 = 32
    input  wire [6:0]  cfg_wrap_bottom,
    input  wire [6:0]  cfg_wrap_top,
    input  wire [6:0]  cfg_start_pc,
    input  wire [1:0]  cfg_engine_id,
    // bit pipe (docs/SEMANTICS.md section 7)
    input  wire [15:0] cfg_crc_poly,
    input  wire [15:0] cfg_crc_init,
    input  wire [15:0] cfg_crc_res,
    input  wire [3:0]  cfg_crc_wm1,
    input  wire [1:0]  cfg_crc_feed,
    input  wire [3:0]  cfg_run_n,
    input  wire [1:0]  cfg_run_mode,
    input  wire [31:0] cfg_cell_tt,     // LUT3 truth tables, cell k at 8k
    input  wire [35:0] cfg_cell_sel,    // cell k input j select at 9k+3j
    input  wire [3:0]  cfg_cell_reg,
    input  wire [3:0]  cfg_cell_ce,
    input  wire [7:0]  cfg_ovr0,
    input  wire [7:0]  cfg_ovr1,

    // instruction memory (combinational read)
    output wire [6:0]  imem_addr,
    input  wire [19:0] imem_data,

    // pins (already synchronised), 32-bit virtual space, P0..P18 real
    input  wire [31:0] pins_in,
    output wire [31:0] pins_out,      // ODR with bit-pipe pin overrides
    output reg  [31:0] pins_oe,

    // shared flags
    input  wire [7:0]  flags,
    output reg  [7:0]  flag_set,
    output reg  [7:0]  flag_clr,

    // FIFOs
    input  wire        tx_empty,
    input  wire [31:0] tx_data,
    output reg         tx_pop,
    input  wire        rx_full,
    output reg         rx_push,
    output reg  [31:0] rx_data,

    // debug / lockstep observation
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

  localparam [31:0] PIN_MASK = 32'h0007_FFFF;

  // ------------------------------------------------------------------
  // state
  reg [6:0]  pc;
  reg [15:0] x, y, now, dl, divc;
  reg [31:0] osr, isr, prev;
  reg [5:0]  osrc, isrc;
  reg [4:0]  dcnt;
  reg        armed, exec_pending, st_timeout, st_late, st_err, st_halt;
  reg [19:0] exec_word;
  reg [31:0] odr;                                   // output data latches
  reg [15:0] crc;
  reg [3:0]  rlc, q;                               // rlc: run-length count
  reg        crc_en, runhit, last, phase;
  reg [1:0]  force_r;
  assign dbg_crc = crc; assign dbg_run = rlc; assign dbg_q = q;

  assign imem_addr = pc;
  assign dbg_pc = pc;  assign dbg_x = x;  assign dbg_y = y;
  assign dbg_isr = isr; assign dbg_osr = osr; assign dbg_isrc = isrc; assign dbg_osrc = osrc;
  assign dbg_now = now; assign dbg_dl = dl; assign dbg_dcnt = dcnt;

  wire [3:0] cell_o;                     // bit-pipe cell outputs (assigned below)
  wire       crcok_w;
  wire [7:0] status = {st_halt, st_err, rx_full, tx_empty, crcok_w, runhit, st_late, st_timeout};
  assign dbg_status = status;

  // ------------------------------------------------------------------
  // helpers
  function [31:0] rotl;
    input [31:0] v; input [4:0] s;
    reg [63:0] t;
    begin t = {v, v} << s; rotl = t[63:32]; end
  endfunction

  function [31:0] rotr;
    input [31:0] v; input [4:0] s;
    reg [63:0] t;
    begin t = {v, v} >> s; rotr = t[31:0]; end
  endfunction

  function [31:0] nmask;
    input [5:0] n;
    begin nmask = (n >= 6'd32) ? 32'hFFFF_FFFF : ((32'd1 << n) - 32'd1); end
  endfunction

  function [31:0] win_write;
    input [31:0] r; input [4:0] base; input [5:0] count; input [31:0] v;
    reg [31:0] m;
    begin
      m = (count == 6'd0) ? 32'd0 : rotl(nmask(count), base);
      win_write = ((r & ~m) | (rotl(v & nmask(count), base) & m)) & PIN_MASK;
    end
  endfunction

  function [31:0] rev32;
    input [31:0] v; integer i;
    begin for (i = 0; i < 32; i = i + 1) rev32[i] = v[31 - i]; end
  endfunction

  // ------------------------------------------------------------------
  // decode
  wire [19:0] instr  = exec_pending ? exec_word : imem_data;
  wire [3:0]  op     = instr[19:16];
  wire [4:0]  ds     = instr[15:11];
  wire [10:0] a      = instr[10:0];

  wire [4:0]  dly_mask = 5'b11111 >> cfg_side_bits;
  wire [4:0]  delay    = ds & dly_mask;
  wire [2:0]  side_val = ds >> (3'd5 - {1'b0, cfg_side_bits});

  wire [31:0] pin_in   = rotr(pins_in, cfg_in_base);
  wire [5:0]  pull_thr = (cfg_pull_thresh == 5'd0) ? 6'd32 : {1'b0, cfg_pull_thresh};
  wire [5:0]  push_thr = (cfg_push_thresh == 5'd0) ? 6'd32 : {1'b0, cfg_push_thresh};
  wire [5:0]  n        = (a[7:3] == 5'd0) ? 6'd32 : {1'b0, a[7:3]};

  wire tick = cfg_enable && (divc == cfg_div);
  wire run  = tick && !cfg_restart;   // restart has priority over execution

  // ------------------------------------------------------------------
  // Shared datapath. Only one instruction executes per tick, and each
  // needs at most one right shift, one left shift and one pin-window
  // write, so these units are built once and the decode below only
  // chooses their operands (cuts engine area roughly in half).
  wire is_in  = (op == 4'h2);
  wire is_out = (op == 4'h3);
  wire refill = cfg_autopull && (osrc >= pull_thr);
  wire [31:0] osr_src_w = refill ? tx_data : osr;   // OUT shifts from the refilled OSR
  wire [31:0] m_n = nmask(n);



  // one 32-bit source mux shared by in and mov (mov encoding; in is remapped)
  reg [3:0]  src_sel;
  always @* begin
    if (is_in) case (a[10:8])
      3'd0: src_sel = 4'd0;   // pins
      3'd1: src_sel = 4'd1;   // x
      3'd2: src_sel = 4'd2;   // y
      3'd4: src_sel = 4'd6;   // isr
      3'd5: src_sel = 4'd7;   // osr
      3'd6: src_sel = 4'd8;   // lut (cell outputs)
      3'd7: src_sel = 4'd9;   // crc
      default: src_sel = 4'd3; // null
    endcase else src_sel = {1'b0, a[5:3]};
  end
  reg [31:0] mov_s;
  always @* begin
    case (src_sel)
      4'd0: mov_s = pin_in;
      4'd1: mov_s = {16'd0, x};
      4'd2: mov_s = {16'd0, y};
      4'd4: mov_s = {16'd0, now};
      4'd5: mov_s = {24'd0, status};
      4'd6: mov_s = isr;
      4'd7: mov_s = osr;
      4'd8: mov_s = {28'd0, cell_o};
      4'd9: mov_s = {16'd0, crc};
      default: mov_s = 32'd0;
    endcase
  end
  wire [31:0] in_v = mov_s & m_n;
  reg [31:0] mov_v;
  always @* begin
    case (a[7:6])
      2'd1: mov_v = ~mov_s;
      2'd2: mov_v = rev32(mov_s);
      2'd3: mov_v = mov_s + 32'd1;
      default: mov_v = mov_s;
    endcase
  end

  // right shifter: IN-right (isr, n); OUT-right (osr, n); OUT-left (osr, 32-n)
  wire [5:0]  rs_amt = (is_out && !cfg_out_right) ? (6'd32 - n) : n;
  wire [31:0] rs_in  = is_in ? isr : osr_src_w;
  wire [31:0] rs_out = (rs_amt[5]) ? 32'd0 : (rs_in >> rs_amt[4:0]);
  // left shifter: IN-right (in_v, 32-n); IN-left (isr, n); OUT-left (osr, n)
  wire [5:0]  ls_amt = (is_in && cfg_in_right) ? (6'd32 - n) : n;
  wire [31:0] ls_in  = is_in ? (cfg_in_right ? in_v : isr) : osr_src_w;
  wire [31:0] ls_out = (ls_amt[5]) ? 32'd0 : (ls_in << ls_amt[4:0]);

  wire [31:0] in_isr  = cfg_in_right ? (rs_out | ls_out) : (ls_out | in_v);
  wire [31:0] out_v   = cfg_out_right ? (osr_src_w & m_n) : rs_out;
  wire [31:0] out_osr = cfg_out_right ? rs_out : ls_out;

  // ------------------------------------------------------------------
  // Bit pipe (SEMANTICS.md 7): strobes, LUT cells, CRC and run units.
  wire exec_tick = run && !st_halt && (dcnt == 5'd0);
  wire pipe_n1   = (a[7:3] == 5'd1);
  wire in_ok     = !(cfg_autopush && ({1'b0, isrc} + {1'b0, n}) >= {1'b0, push_thr} && rx_full);
  wire out_ok    = !(cfg_autopull && osrc >= pull_thr && tx_empty);
  wire is_bit    = (op == 4'hA);
  wire stb_in    = exec_tick && is_in  && a[2] && pipe_n1 && in_ok;
  wire stb_out   = exec_tick && is_out && a[2] && pipe_n1 && out_ok;
  wire stb_bit   = exec_tick && is_bit && (a[10:8] == 3'd2);
  wire strobe    = stb_in | stb_out | stb_bit;
  wire tx_eff    = stb_out ? out_v[0] : (stb_bit && !a[1]) ? a[0] : last;
  wire r_bit     = stb_out ? out_v[0] : stb_in ? in_v[0] : (a[1] ? cell_o[0] : a[0]);
  wire crc_fed   = crc_en && ((stb_out && cfg_crc_feed[0]) || (stb_in && cfg_crc_feed[1]));

  wire [15:0] crc_mask = 16'hFFFF >> (4'd15 - cfg_crc_wm1);
  assign crcok_w = ((crc ^ cfg_crc_res) & crc_mask) == 16'd0;
  wire        crc_msb = crc[cfg_crc_wm1];
  wire        bp_pin  = pins_in[cfg_in_base];

  // 8-source bus (SEMANTICS.md 7.3); c0/c1 = cells 0/1 as this cell may see them
  function src_bit;
    input [2:0] sel; input tx, lst, ph, pn, c0, c1; input [1:0] fr;
    begin
      case (sel)
        3'd0: src_bit = tx;  3'd1: src_bit = lst; 3'd2: src_bit = ph;    3'd3: src_bit = pn;
        3'd4: src_bit = c0;  3'd5: src_bit = c1;  3'd6: src_bit = fr[0]; default: src_bit = fr[1];
      endcase
    end
  endfunction

  wire [3:0] cell_f;
  genvar ck;
  generate
    for (ck = 0; ck < 4; ck = ck + 1) begin : g_cell
      // cells below k are seen combinationally, k and above only as flops;
      // chosen at elaboration time so no loop exists even structurally
      wire c0v, c1v;
      if (ck > 0) begin : g_c0c assign c0v = cell_o[0]; end else begin : g_c0f assign c0v = q[0]; end
      if (ck > 1) begin : g_c1c assign c1v = cell_o[1]; end else begin : g_c1f assign c1v = q[1]; end
      wire [8:0] sel = cfg_cell_sel[9*ck +: 9];
      wire [2:0] idx = {src_bit(sel[8:6], tx_eff, last, phase, bp_pin, c0v, c1v, force_r),
                        src_bit(sel[5:3], tx_eff, last, phase, bp_pin, c0v, c1v, force_r),
                        src_bit(sel[2:0], tx_eff, last, phase, bp_pin, c0v, c1v, force_r)};
      assign cell_f[ck] = cfg_cell_tt[8*ck + idx];
      assign cell_o[ck] = cfg_cell_reg[ck] ? q[ck] : cell_f[ck];
    end
  endgenerate

  // pin overrides drive the cell flip-flop outputs; override 1 wins
  wire [31:0] ov0m = cfg_ovr0[7] ? (32'd1 << cfg_ovr0[4:0]) : 32'd0;
  wire [31:0] ov1m = cfg_ovr1[7] ? (32'd1 << cfg_ovr1[4:0]) : 32'd0;
  wire [31:0] po0  = (odr & ~ov0m) | (q[cfg_ovr0[6:5]] ? ov0m : 32'd0);
  assign pins_out  = ((po0 & ~ov1m) | (q[cfg_ovr1[6:5]] ? ov1m : 32'd0)) & PIN_MASK;

  // pin-window writer: out pins/pindirs, mov pins, set pins/pindirs
  wire use_set = (op == 4'h6);
  wire [4:0]  w_base  = use_set ? cfg_set_base : cfg_out_base;
  wire [5:0]  w_count = use_set ? {2'b00, cfg_set_count} : cfg_out_count;
  wire [31:0] w_val   = use_set ? {24'd0, a[7:0]} : (is_out ? out_v : mov_v);
  wire [31:0] w_mask  = (w_count == 6'd0) ? 32'd0 : rotl(nmask(w_count), w_base);
  wire [31:0] w_bits  = rotl(w_val, w_base);        // bits outside w_mask are discarded
  wire [31:0] w_odr   = ((odr & ~w_mask) | (w_bits & w_mask)) & PIN_MASK;
  wire [31:0] w_oer   = ((pins_oe  & ~w_mask) | (w_bits & w_mask)) & PIN_MASK;

  // shared 16-bit adder: tick (DL/NOW + imm/X) and alu (add imm, add/sub other)
  wire        is_tick = (op == 4'h8);
  wire [15:0] alu_r   = a[7] ? y : x;
  wire [15:0] alu_o   = a[7] ? x : y;
  wire        alu_sub = (a[10:8] == 3'd7);
  wire [15:0] add_a   = is_tick ? ((a[8] == 1'b0) ? dl : now) : alu_r;
  wire [15:0] add_b   = is_tick ? (a[9] ? x : {8'd0, a[7:0]}) :
                        (a[10:8] == 3'd0) ? {{9{a[6]}}, a[6:0]} :
                        alu_sub ? ~alu_o : alu_o;
  wire [15:0] add_out = add_a + add_b + {15'd0, (!is_tick && alu_sub)};
  // one right shifter for alu shr; shl = reverse, shift right, reverse
  function [15:0] rev16; input [15:0] v; integer i;
    begin for (i = 0; i < 16; i = i + 1) rev16[i] = v[15 - i]; end
  endfunction
  wire [15:0] sh_in  = (a[10:8] == 3'd4) ? rev16(alu_r) : alu_r;
  wire [15:0] sh_out = sh_in >> a[3:0];
  wire [15:0] alu_sh = (a[10:8] == 3'd4) ? rev16(sh_out) : sh_out;

  // side-set: at most 3 pins, so decode positions instead of rotating 32 bits
  wire [4:0]  sp0 = cfg_side_base, sp1 = cfg_side_base + 5'd1, sp2 = cfg_side_base + 5'd2;
  wire [31:0] sd0 = 32'd1 << sp0, sd1 = 32'd1 << sp1, sd2 = 32'd1 << sp2;
  wire [31:0] side_mask = ((cfg_side_bits >= 2'd1) ? sd0 : 32'd0) |
                          ((cfg_side_bits >= 2'd2) ? sd1 : 32'd0) |
                          ((cfg_side_bits == 2'd3) ? sd2 : 32'd0);
  wire [31:0] side_bits_v = (side_val[0] ? sd0 : 32'd0) | (side_val[1] ? sd1 : 32'd0) |
                            (side_val[2] ? sd2 : 32'd0);

  // wait/edge: single-bit selects instead of rotating the whole pin vector
  wire [4:0] w_idx = cfg_in_base + a[4:0];
  wire       w_pbit  = pins_in[w_idx];
  wire       w_pprev = prev[w_idx];

  // ------------------------------------------------------------------
  // next-state logic
  reg [6:0]  n_pc;
  reg [15:0] n_x, n_y, n_dl;
  reg [31:0] n_osr, n_isr, n_odr, n_oer;
  reg [5:0]  n_osrc, n_isrc;
  reg [4:0]  n_dcnt;
  reg        n_armed, n_exec_pending, n_timeout, n_late, n_err, n_halt;
  reg [19:0] n_exec_word;
  reg [15:0] n_crc;
  reg [3:0]  n_run, n_q, run_c;
  reg        n_crc_en, n_runhit, n_last, n_phase, ph_t, qual;
  reg [1:0]  n_force;
  reg [15:0] crc_sh;
  integer    ci;

  reg        complete, jump, set_exec, cond, cnd, pbit, pprev, fl;
  reg [6:0]  jtarget;
  reg [31:0] v, sv, osr_src;
  reg [15:0] r, o, res, now1;
  reg [2:0]  fidx;
  reg [16:0] dd;
  reg [6:0]  isum, osum;

  always @* begin
    n_pc = pc; n_x = x; n_y = y; n_dl = dl;
    n_osr = osr; n_isr = isr; n_osrc = osrc; n_isrc = isrc;
    n_odr = odr; n_oer = pins_oe; n_dcnt = dcnt;
    n_crc = crc; n_crc_en = crc_en; n_run = rlc; n_runhit = runhit; n_last = last;
    n_q = q; n_phase = phase; n_force = force_r; ph_t = 1'b0;
    n_armed = armed; n_exec_pending = exec_pending; n_exec_word = exec_word;
    n_timeout = st_timeout; n_late = st_late; n_err = st_err; n_halt = st_halt;
    tx_pop = 1'b0; rx_push = 1'b0; rx_data = isr; flag_set = 8'd0; flag_clr = 8'd0;
    complete = 1'b1; jump = 1'b0; jtarget = 7'd0; set_exec = 1'b0;
    cond = 1'b0; cnd = 1'b0; v = 32'd0; sv = 32'd0; osr_src = osr;
    r = 16'd0; o = 16'd0; res = 16'd0; fidx = 3'd0; fl = 1'b0; dd = 17'd0; isum = 7'd0; osum = 7'd0;
    now1 = now + 16'd1;
    pbit = 1'b0; pprev = 1'b0;

    if (run && !st_halt && dcnt != 5'd0) begin
      n_dcnt = dcnt - 5'd1;
    end else if (run && !st_halt) begin
      case (op)
        // ---------------- jmp
        4'h0: begin
          case (a[10:7])
            4'd0:  cond = 1'b1;
            4'd1:  cond = (x == 16'd0);
            4'd2:  cond = (x != 16'd0);
            4'd3:  cond = (y == 16'd0);
            4'd4:  cond = (y != 16'd0);
            4'd5:  cond = (x != y);
            4'd6:  cond = (x < y);
            4'd7:  cond = pins_in[cfg_jmp_pin];
            4'd8:  cond = (osrc < pull_thr);
            4'd11: cond = st_timeout;
            4'd12: cond = st_late;
            4'd13: cond = flags[cfg_flag_sel];
            4'd15: cond = tx_empty;
            4'd9:  cond = runhit;
            4'd10: cond = crcok_w;
            4'd14: cond = cell_o[0];
            default: cond = 1'b0;
          endcase
          if (a[10:7] == 4'd2) n_x = x - 16'd1;
          if (a[10:7] == 4'd4) n_y = y - 16'd1;
          if (a[10:7] == 4'd12) n_late = 1'b0;
          if (a[10:7] == 4'd9)  n_runhit = 1'b0;
          if (cond) begin jump = 1'b1; jtarget = a[6:0]; end
        end
        // ---------------- wait
        4'h1: begin
          pbit  = w_pbit;
          pprev = w_pprev;
          case (a[9:7])
            3'd0: cnd = ((a[5] ? 1'b0 : pins_in[a[4:0]]) == a[10]);
            3'd1: cnd = (pbit == a[10]);
            3'd2: cnd = (flags[a[2:0]] == a[10]);
            3'd3: cnd = (cell_o[a[1:0]] == a[10]);
            3'd4: cnd = a[10] ? (!pprev && pbit) : (pprev && !pbit);
            3'd5: cnd = (pprev != pbit);
            3'd6: cnd = ((now[5:0] == a[5:0]) == a[10]);
            default: cnd = ((!tx_empty) == a[10]);
          endcase
          if (cnd)              n_timeout = 1'b0;
          else if (a[6] && y == 16'd0) n_timeout = 1'b1;
          else if (a[6]) begin  n_y = y - 16'd1; complete = 1'b0; end
          else                  complete = 1'b0;
        end
        // ---------------- in
        4'h2: begin
          if (a[2] && !pipe_n1) begin
            n_err = 1'b1; n_halt = 1'b1; complete = 1'b0;   // only 1-bit shifts enter the pipe
          end else if (!in_ok) begin
            complete = 1'b0;
          end else begin
            sv = in_isr;
            n_isr  = sv;
            isum   = {1'b0, isrc} + {1'b0, n};          // 7 bits: 32 + 32 must not wrap
            n_isrc = (isum > 7'd32) ? 6'd32 : isum[5:0];
            if (cfg_autopush && n_isrc >= push_thr) begin
              rx_push = 1'b1; rx_data = sv; n_isr = 32'd0; n_isrc = 6'd0;
            end
          end
        end
        // ---------------- out
        4'h3: begin
          if (a[2] && !pipe_n1) begin
            n_err = 1'b1; n_halt = 1'b1; complete = 1'b0;
          end else if (!out_ok) begin
            complete = 1'b0;
          end else begin
            n_osrc = osrc;
            if (refill) begin tx_pop = 1'b1; n_osrc = 6'd0; end
            v     = out_v;
            n_osr = out_osr;
            osum   = {1'b0, n_osrc} + {1'b0, n};        // 7 bits: 32 + 32 must not wrap
            n_osrc = (osum > 7'd32) ? 6'd32 : osum[5:0];
            case (a[10:8])
              3'd0: n_odr = w_odr;
              3'd1: n_x = v[15:0];
              3'd2: n_y = v[15:0];
              3'd4: n_oer = w_oer;
              3'd5: begin jump = 1'b1; jtarget = v[6:0]; end
              3'd6: begin n_isr = v; n_isrc = n; end
              3'd7: begin set_exec = 1'b1; n_exec_word = v[19:0]; end
              default: ;
            endcase
          end
        end
        // ---------------- push / pull
        4'h4: begin
          if (!a[10]) begin
            if (a[9] && isrc < push_thr) begin
            end else if (rx_full && a[8]) begin
              complete = 1'b0;
            end else begin
              if (!rx_full) begin rx_push = 1'b1; rx_data = isr; end
              n_isr = 32'd0; n_isrc = 6'd0;
            end
          end else begin
            if (a[9] && osrc < pull_thr) begin
            end else if (tx_empty && a[8]) begin
              complete = 1'b0;
            end else begin
              if (tx_empty) n_osr = {16'd0, x};
              else begin n_osr = tx_data; tx_pop = 1'b1; end
              n_osrc = 6'd0;
            end
          end
        end
        // ---------------- mov
        4'h5: begin
          v = mov_v;
          case (a[10:8])
            3'd0: n_odr = w_odr;
            3'd1: n_x = v[15:0];
            3'd2: n_y = v[15:0];
            3'd3: n_dl = v[15:0];
            3'd4: begin set_exec = 1'b1; n_exec_word = v[19:0]; end
            3'd5: begin jump = 1'b1; jtarget = v[6:0]; end
            3'd6: begin n_isr = v; n_isrc = 6'd0; end
            default: begin n_osr = v; n_osrc = 6'd0; end
          endcase
        end
        // ---------------- set
        4'h6: begin
          case (a[10:8])
            3'd0: n_odr = w_odr;
            3'd1: n_x = {8'd0, a[7:0]};
            3'd2: n_y = {8'd0, a[7:0]};
            3'd3: n_oer = w_oer;
            3'd4: n_x = {a[7:0], x[7:0]};
            3'd5: n_y = {a[7:0], y[7:0]};
            3'd6: begin
              if (a[0]) n_timeout = 1'b0;
              if (a[1]) n_late    = 1'b0;
            end
            default: begin n_err = 1'b1; n_halt = 1'b1; complete = 1'b0; end
          endcase
        end
        // ---------------- flag
        4'h7: begin
          fidx = a[8] ? {a[2], a[1:0] + cfg_engine_id} : a[2:0];
          fl   = flags[fidx];
          case (a[10:9])
            2'd0: flag_set[fidx] = 1'b1;
            2'd1: flag_clr[fidx] = 1'b1;
            2'd2: begin
              if (!armed) begin flag_set[fidx] = 1'b1; n_armed = 1'b1; complete = 1'b0; end
              else if (fl) complete = 1'b0;
            end
            default: begin
              if (fl) flag_clr[fidx] = 1'b1;
              else    complete = 1'b0;
            end
          endcase
        end
        // ---------------- tick
        4'h8: begin
          if (!armed) begin
            n_dl = add_out;
            if (a[10]) begin
              dd = {1'b0, n_dl} - {1'b0, now1};
              if (dd[15]) begin n_late = 1'b1; ph_t = 1'b1; end   // signed 16-bit difference < 0
              else if (dd[15:0] != 16'd0) begin n_armed = 1'b1; complete = 1'b0; end
              else ph_t = 1'b1;
            end
          end else if (now1 != dl) begin
            complete = 1'b0;
          end else begin
            ph_t = 1'b1;
          end
        end
        // ---------------- alu
        4'h9: begin
          case (a[10:8])
            3'd1: res = alu_r & {9'd0, a[6:0]};
            3'd2: res = alu_r | {9'd0, a[6:0]};
            3'd3: res = alu_r ^ {9'd0, a[6:0]};
            3'd4, 3'd5: res = alu_sh;
            default: res = add_out;              // add imm, add other, sub other
          endcase
          if (a[7]) n_y = res; else n_x = res;
        end
        // ---------------- bit (v0.4)
        4'hA: begin
          case (a[10:8])
            3'd0: begin
              if (a[0]) n_crc = cfg_crc_init & crc_mask;
              if (a[1]) n_crc_en = 1'b0;
              if (a[2]) n_crc_en = 1'b1;
            end
            3'd1: begin
              if (a[0]) n_run = 4'd0;
              if (a[1]) n_runhit = 1'b0;
            end
            3'd2: ;                                    // strobe: handled by the bit pipe
            3'd3: n_force = a[1:0];
            default: begin n_err = 1'b1; n_halt = 1'b1; complete = 1'b0; end
          endcase
        end
        // ---------------- reserved
        default: begin n_err = 1'b1; n_halt = 1'b1; complete = 1'b0; end
      endcase

      // side-set wins over the instruction's own pin write
      if (cfg_side_bits != 2'd0)
        n_odr = ((n_odr & ~side_mask) | (side_bits_v & side_mask)) & PIN_MASK;

      if (complete) begin
        n_armed = 1'b0;
        n_dcnt  = delay;
        n_exec_pending = set_exec;
        if (jump)               n_pc = jtarget;
        else if (exec_pending)  n_pc = pc;
        else if (pc == cfg_wrap_top) n_pc = cfg_wrap_bottom;
        else                    n_pc = pc + 7'd1;
      end

      // ---- bit pipe state (every executed tick)
      for (ci = 0; ci < 4; ci = ci + 1)
        if (!cfg_cell_ce[ci] || strobe) n_q[ci] = cell_f[ci];
      if (strobe) begin
        if (cfg_run_n != 4'd0) begin
          qual  = cfg_run_mode[1] ? (r_bit == last) : (r_bit == cfg_run_mode[0]);
          run_c = qual ? rlc + 4'd1 : (cfg_run_mode[1] ? 4'd1 : 4'd0);
          if (run_c == cfg_run_n) begin n_runhit = 1'b1; n_run = 4'd0; end
          else n_run = run_c;
        end
        if (crc_fed) begin
          crc_sh = {crc[14:0], 1'b0} ^ ((crc_msb ^ r_bit) ? cfg_crc_poly : 16'd0);
          n_crc  = crc_sh & crc_mask;
        end
        n_last = r_bit;
      end
      if (ph_t && complete) n_phase = ~phase;
    end
  end

  // ------------------------------------------------------------------
  always @(posedge clk) begin
    if (!rst_n) begin
      pc <= 7'd0; x <= 16'd0; y <= 16'd0; now <= 16'd0; dl <= 16'd0; divc <= 16'd0;
      osr <= 32'd0; isr <= 32'd0; prev <= 32'd0; osrc <= 6'd0; isrc <= 6'd0;
      dcnt <= 5'd0; armed <= 1'b0; exec_pending <= 1'b0; exec_word <= 20'd0;
      st_timeout <= 1'b0; st_late <= 1'b0; st_err <= 1'b0; st_halt <= 1'b0;
      odr <= 32'd0; pins_oe <= 32'd0;
      crc <= 16'd0; crc_en <= 1'b0; rlc <= 4'd0; runhit <= 1'b0; last <= 1'b0;
      q <= 4'd0; phase <= 1'b0; force_r <= 2'd0;
    end else if (cfg_restart) begin
      pc <= cfg_start_pc; dcnt <= 5'd0; st_halt <= 1'b0; st_err <= 1'b0;
      exec_pending <= 1'b0; armed <= 1'b0;
      isr <= 32'd0; osr <= 32'd0; isrc <= 6'd0; osrc <= 6'd0;
    end else if (!cfg_enable) begin
      divc <= 16'd0;
    end else if (!tick) begin
      divc <= divc + 16'd1;
    end else begin
      divc <= 16'd0;
      now  <= now + 16'd1;
      prev <= pins_in;
      pc <= n_pc; x <= n_x; y <= n_y; dl <= n_dl;
      osr <= n_osr; isr <= n_isr; osrc <= n_osrc; isrc <= n_isrc;
      dcnt <= n_dcnt; armed <= n_armed;
      exec_pending <= n_exec_pending; exec_word <= n_exec_word;
      st_timeout <= n_timeout; st_late <= n_late; st_err <= n_err; st_halt <= n_halt;
      odr <= n_odr; pins_oe <= n_oer;
      crc <= n_crc; crc_en <= n_crc_en; rlc <= n_run; runhit <= n_runhit; last <= n_last;
      q <= n_q; phase <= n_phase; force_r <= n_force;
    end
  end

`ifdef FORMAL
  // ------------------------------------------------------------------
  // Formal properties (test/formal/engine.sby), proven by k-induction for
  // every program, configuration and input sequence. Not synthesised.
  reg f_init = 1'b0;
  always @(posedge clk) f_init <= 1'b1;
  always @(*) if (!f_init) assume (!rst_n);

  always @(*) begin
    if (rst_n) begin
      // FIFO protocol: never pop an empty TX FIFO or push into a full RX FIFO
      assert (!(tx_pop && tx_empty));
      assert (!(rx_push && rx_full));
    end
    if (f_init) begin
      // P19..P31 do not exist and are never driven
      assert (odr[31:19] == 13'd0);
      assert (pins_oe[31:19] == 13'd0);
      // shift counters stay in range
      assert (osrc <= 6'd32);
      assert (isrc <= 6'd32);
    end
  end

  always @(posedge clk) if (f_init && $past(f_init) && $past(rst_n) && rst_n) begin
    // a halted engine is frozen until restarted
    if ($past(st_halt) && !$past(cfg_restart)) begin
      assert (pc == $past(pc));
      assert (x == $past(x) && y == $past(y));
      assert (isr == $past(isr) && osr == $past(osr));
      assert (odr == $past(odr) && pins_oe == $past(pins_oe));
    end
    // the deadline rule: an armed `tick ... wait` never releases early
    if ($past(run) && !$past(st_halt) && $past(dcnt) == 5'd0 && $past(armed)
        && $past(op) == 4'h8 && $past(now) + 16'd1 != $past(dl)) begin
      assert (pc == $past(pc));
      assert (armed);
    end
  end
`endif

endmodule
