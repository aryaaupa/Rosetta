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

    // instruction memory (combinational read)
    output wire [6:0]  imem_addr,
    input  wire [19:0] imem_data,

    // pins (already synchronised), 32-bit virtual space, P0..P18 real
    input  wire [31:0] pins_in,
    output reg  [31:0] pins_out,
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
    output wire [7:0]  dbg_status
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

  assign imem_addr = pc;
  assign dbg_pc = pc;  assign dbg_x = x;  assign dbg_y = y;
  assign dbg_isr = isr; assign dbg_osr = osr; assign dbg_isrc = isrc; assign dbg_osrc = osrc;
  assign dbg_now = now; assign dbg_dl = dl; assign dbg_dcnt = dcnt;

  wire [7:0] status = {st_halt, st_err, rx_full, tx_empty, 1'b0, 1'b0, st_late, st_timeout};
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
  wire [31:0] prev_in  = rotr(prev, cfg_in_base);
  wire [5:0]  pull_thr = (cfg_pull_thresh == 5'd0) ? 6'd32 : {1'b0, cfg_pull_thresh};
  wire [5:0]  push_thr = (cfg_push_thresh == 5'd0) ? 6'd32 : {1'b0, cfg_push_thresh};
  wire [5:0]  n        = (a[7:3] == 5'd0) ? 6'd32 : {1'b0, a[7:3]};

  wire tick = cfg_enable && (divc == cfg_div);
  wire run  = tick && !cfg_restart;   // restart has priority over execution

  // ------------------------------------------------------------------
  // next-state logic
  reg [6:0]  n_pc;
  reg [15:0] n_x, n_y, n_dl;
  reg [31:0] n_osr, n_isr, n_odr, n_oer;
  reg [5:0]  n_osrc, n_isrc;
  reg [4:0]  n_dcnt;
  reg        n_armed, n_exec_pending, n_timeout, n_late, n_err, n_halt;
  reg [19:0] n_exec_word;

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
    n_odr = pins_out; n_oer = pins_oe; n_dcnt = dcnt;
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
            default: cond = 1'b0;   // 9 run, 10 crcok, 14 lut: v0.4
          endcase
          if (a[10:7] == 4'd2) n_x = x - 16'd1;
          if (a[10:7] == 4'd4) n_y = y - 16'd1;
          if (a[10:7] == 4'd12) n_late = 1'b0;
          if (cond) begin jump = 1'b1; jtarget = a[6:0]; end
        end
        // ---------------- wait
        4'h1: begin
          pbit  = pin_in[a[4:0]];
          pprev = prev_in[a[4:0]];
          case (a[9:7])
            3'd0: cnd = ((a[5] ? 1'b0 : pins_in[a[4:0]]) == a[10]);
            3'd1: cnd = (pbit == a[10]);
            3'd2: cnd = (flags[a[2:0]] == a[10]);
            3'd3: cnd = (1'b0 == a[10]);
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
          if (cfg_autopush && ({1'b0, isrc} + {1'b0, n}) >= {1'b0, push_thr} && rx_full) begin
            complete = 1'b0;
          end else begin
            case (a[10:8])
              3'd0: v = pin_in;
              3'd1: v = {16'd0, x};
              3'd2: v = {16'd0, y};
              3'd4: v = isr;
              3'd5: v = osr;
              default: v = 32'd0;   // null, lut, crc (v0.4)
            endcase
            v = v & nmask(n);
            if (n == 6'd32)       sv = v;
            else if (cfg_in_right) sv = (isr >> n) | (v << (6'd32 - n));
            else                  sv = (isr << n) | v;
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
          if (cfg_autopull && osrc >= pull_thr && tx_empty) begin
            complete = 1'b0;
          end else begin
            n_osrc = osrc;
            if (cfg_autopull && osrc >= pull_thr) begin
              osr_src = tx_data; tx_pop = 1'b1; n_osrc = 6'd0;
            end
            if (cfg_out_right) begin
              v     = osr_src & nmask(n);
              n_osr = (n == 6'd32) ? 32'd0 : (osr_src >> n);
            end else begin
              v     = (n == 6'd32) ? osr_src : (osr_src >> (6'd32 - n));
              n_osr = (n == 6'd32) ? 32'd0 : (osr_src << n);
            end
            osum   = {1'b0, n_osrc} + {1'b0, n};        // 7 bits: 32 + 32 must not wrap
            n_osrc = (osum > 7'd32) ? 6'd32 : osum[5:0];
            case (a[10:8])
              3'd0: n_odr = win_write(pins_out, cfg_out_base, cfg_out_count, v);
              3'd1: n_x = v[15:0];
              3'd2: n_y = v[15:0];
              3'd4: n_oer = win_write(pins_oe, cfg_out_base, cfg_out_count, v);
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
          case (a[5:3])
            3'd0: v = pin_in;
            3'd1: v = {16'd0, x};
            3'd2: v = {16'd0, y};
            3'd3: v = 32'd0;
            3'd4: v = {16'd0, now};
            3'd5: v = {24'd0, status};
            3'd6: v = isr;
            default: v = osr;
          endcase
          case (a[7:6])
            2'd1: v = ~v;
            2'd2: v = rev32(v);
            2'd3: v = v + 32'd1;
            default: ;
          endcase
          case (a[10:8])
            3'd0: n_odr = win_write(pins_out, cfg_out_base, cfg_out_count, v);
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
            3'd0: n_odr = win_write(pins_out, cfg_set_base, {2'b00, cfg_set_count}, {24'd0, a[7:0]});
            3'd1: n_x = {8'd0, a[7:0]};
            3'd2: n_y = {8'd0, a[7:0]};
            3'd3: n_oer = win_write(pins_oe, cfg_set_base, {2'b00, cfg_set_count}, {24'd0, a[7:0]});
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
            r = (a[9:8] == 2'd0 || a[9:8] == 2'd2) ? dl : now;
            o = a[9] ? x : {8'd0, a[7:0]};
            n_dl = r + o;
            if (a[10]) begin
              dd = {1'b0, n_dl} - {1'b0, now1};
              if (dd[15]) n_late = 1'b1;               // signed 16-bit difference < 0
              else if (dd[15:0] != 16'd0) begin n_armed = 1'b1; complete = 1'b0; end
            end
          end else if (now1 != dl) begin
            complete = 1'b0;
          end
        end
        // ---------------- alu
        4'h9: begin
          r = a[7] ? y : x;
          o = a[7] ? x : y;
          case (a[10:8])
            3'd0: res = r + {{9{a[6]}}, a[6:0]};
            3'd1: res = r & {9'd0, a[6:0]};
            3'd2: res = r | {9'd0, a[6:0]};
            3'd3: res = r ^ {9'd0, a[6:0]};
            3'd4: res = r << a[3:0];
            3'd5: res = r >> a[3:0];
            3'd6: res = r + o;
            default: res = r - o;
          endcase
          if (a[7]) n_y = res; else n_x = res;
        end
        // ---------------- bit (v0.4)
        4'hA: ;
        // ---------------- reserved
        default: begin n_err = 1'b1; n_halt = 1'b1; complete = 1'b0; end
      endcase

      // side-set wins over the instruction's own pin write
      if (cfg_side_bits != 2'd0)
        n_odr = win_write(n_odr, cfg_side_base, {4'd0, cfg_side_bits}, {29'd0, side_val});

      if (complete) begin
        n_armed = 1'b0;
        n_dcnt  = delay;
        n_exec_pending = set_exec;
        if (jump)               n_pc = jtarget;
        else if (exec_pending)  n_pc = pc;
        else if (pc == cfg_wrap_top) n_pc = cfg_wrap_bottom;
        else                    n_pc = pc + 7'd1;
      end
    end
  end

  // ------------------------------------------------------------------
  always @(posedge clk) begin
    if (!rst_n) begin
      pc <= 7'd0; x <= 16'd0; y <= 16'd0; now <= 16'd0; dl <= 16'd0; divc <= 16'd0;
      osr <= 32'd0; isr <= 32'd0; prev <= 32'd0; osrc <= 6'd0; isrc <= 6'd0;
      dcnt <= 5'd0; armed <= 1'b0; exec_pending <= 1'b0; exec_word <= 20'd0;
      st_timeout <= 1'b0; st_late <= 1'b0; st_err <= 1'b0; st_halt <= 1'b0;
      pins_out <= 32'd0; pins_oe <= 32'd0;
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
      pins_out <= n_odr; pins_oe <= n_oer;
    end
  end

endmodule
