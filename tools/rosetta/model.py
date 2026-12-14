"""Rosetta golden model (v0.3): a cycle-accurate Python model of one engine,
written directly from docs/SEMANTICS.md, independently of the RTL.

`EngineHarness` mirrors the RTL test wrapper (src/rosetta_engine_tb.v):
2-flop input synchroniser, one engine, 4-deep TX/RX FIFOs, 8 shared flags.
Each call to `clock()` is one rising edge of `clk`.
"""
from dataclasses import dataclass, field
from collections import deque

from . import isa

M32 = 0xFFFFFFFF
M16 = 0xFFFF
PIN_MASK = (1 << 19) - 1  # P0..P18 exist


def rotl(v, s):
    s &= 31
    return ((v << s) | (v >> (32 - s))) & M32 if s else v & M32


def rotr(v, s):
    return rotl(v, (32 - (s & 31)) & 31)


def nmask(n):
    return M32 if n >= 32 else (1 << n) - 1


def bitrev32(v):
    return int(f"{v & M32:032b}"[::-1], 2)


def sext(v, bits):
    v &= (1 << bits) - 1
    return v - (1 << bits) if v >> (bits - 1) else v


def write_window(reg, base, count, val):
    m = rotl(nmask(count), base) if count else 0
    return ((reg & ~m) | (rotl(val & nmask(count), base) & m)) & PIN_MASK


@dataclass
class Config:
    enable: int = 1
    div: int = 0
    side_bits: int = 0
    out_base: int = 0
    out_count: int = 0
    set_base: int = 0
    set_count: int = 0
    side_base: int = 0
    in_base: int = 0
    jmp_pin: int = 0
    flag_sel: int = 0
    out_right: int = 1
    in_right: int = 0
    autopull: int = 0
    autopush: int = 0
    pull_thresh: int = 0   # 0 means 32
    push_thresh: int = 0
    wrap_bottom: int = 0
    wrap_top: int = 127
    start_pc: int = 0
    engine_id: int = 0
    # bit pipe (SEMANTICS.md section 7); packed like the RTL ports
    crc_poly: int = 0
    crc_init: int = 0
    crc_res: int = 0
    crc_wm1: int = 15        # CRC width - 1
    crc_feed: int = 0        # bit 0: out strobes, bit 1: in strobes
    run_n: int = 0
    run_mode: int = 0
    cell_tt: int = 0         # cell k truth table at bits 16k+15..16k
    cell_sel: int = 0        # cell k input j select at bits 16k+4j+3..16k+4j
    cell_reg: int = 0        # bit k: cell k output is its flip-flop
    cell_ce: int = 0         # bit k: cell k flip-flop clocks only on strobes
    ovr0: int = 0            # [7] enable, [6:5] cell, [4:0] pin
    ovr1: int = 0


@dataclass
class Engine:
    cfg: Config
    imem: list = field(default_factory=lambda: [0] * 128)
    pc: int = 0
    x: int = 0
    y: int = 0
    osr: int = 0
    isr: int = 0
    osrc: int = 0
    isrc: int = 0
    now: int = 0
    dl: int = 0
    dcnt: int = 0
    divc: int = 0
    odr: int = 0
    oer: int = 0
    prev: int = 0
    armed: int = 0
    exec_pending: int = 0
    exec_word: int = 0
    timeout: int = 0
    late: int = 0
    err: int = 0
    halt: int = 0
    crc: int = 0
    crc_en: int = 0
    run: int = 0
    runhit: int = 0
    last: int = 0
    q: int = 0
    phase: int = 0
    force: int = 0

    # ------------------------------------------------------------------ bit pipe
    def crc_mask(self):
        return (1 << (self.cfg.crc_wm1 + 1)) - 1

    def crcok(self):
        return int(((self.crc ^ self.cfg.crc_res) & self.crc_mask()) == 0)

    def snapshot(self):
        return dict(crc=self.crc, runhit=self.runhit, force=self.force, q=self.q,
                    last=self.last, phase=self.phase)

    def cells(self, pins, tx, strobe, st=None):
        """Evaluate cell outputs o[0..3] (SEMANTICS.md 7.3) on state `st`
        (default: current), which must be the state at the start of the tick.
        Returns (o, f)."""
        c = self.cfg
        st = st or self.snapshot()
        o, f = [0] * 4, [0] * 4
        for k in range(4):
            idx = 0
            for j in range(4):
                sel = (c.cell_sel >> (16 * k + 4 * j)) & 15
                if sel == 0:
                    v = tx
                elif sel == 1:
                    v = st['last']
                elif sel == 2:
                    v = strobe
                elif sel == 3:
                    v = st['phase']
                elif sel < 8:
                    jj = sel - 4
                    v = o[jj] if jj < k else (st['q'] >> jj) & 1
                elif sel < 12:
                    v = (pins >> ((c.in_base + sel - 8) & 31)) & 1
                elif sel == 12:
                    v = (st['crc'] >> c.crc_wm1) & 1
                elif sel == 13:
                    v = st['runhit']
                else:
                    v = (st['force'] >> (sel - 14)) & 1
                idx |= v << j
            f[k] = (c.cell_tt >> (16 * k + idx)) & 1
            o[k] = (st['q'] >> k) & 1 if (c.cell_reg >> k) & 1 else f[k]
        return o, f

    def pins_visible(self):
        """ODR with pin overrides applied (override 1 wins)."""
        v = self.odr
        for ov in (self.cfg.ovr0, self.cfg.ovr1):
            if ov & 0x80:
                pin, cell = ov & 31, (ov >> 5) & 3
                v = (v & ~(1 << pin)) | (((self.q >> cell) & 1) << pin)
        return v & PIN_MASK

    def restart(self):
        self.pc = self.cfg.start_pc
        self.dcnt = self.halt = self.err = self.exec_pending = self.armed = 0
        self.isr = self.osr = self.isrc = self.osrc = 0

    def state(self):
        return dict(pc=self.pc, x=self.x, y=self.y, osr=self.osr, isr=self.isr,
                    osrc=self.osrc, isrc=self.isrc, now=self.now, dl=self.dl,
                    odr=self.odr, oer=self.oer, dcnt=self.dcnt,
                    status=self.status(0, 0), crc=self.crc, run=self.run, q=self.q)

    def status(self, tx_empty, rx_full):
        return (self.timeout | self.late << 1 | self.runhit << 2 | self.crcok() << 3 |
                tx_empty << 4 | rx_full << 5 | self.err << 6 | self.halt << 7)

    # ------------------------------------------------------------------
    def clock(self, pins, flags, tx_empty, tx_head, rx_full):
        """One clk edge. Returns dict of side effects for the harness."""
        fx = dict(tx_pop=0, rx_push=0, rx_data=0, fset=0, fclr=0)
        c = self.cfg
        if not c.enable:
            self.divc = 0
            return fx
        if self.divc != c.div:
            self.divc = (self.divc + 1) & M16
            return fx
        self.divc = 0
        # ---- engine tick ----
        now, prev = self.now, self.prev
        self.now = (now + 1) & M16
        self.prev = pins
        if self.halt:
            return fx
        if self.dcnt:
            self.dcnt -= 1
            return fx

        from_exec = self.exec_pending
        w = self.exec_word if from_exec else self.imem[self.pc]
        op, ds, a = isa.fields(w)
        sb = c.side_bits
        delay = ds & ((1 << (5 - sb)) - 1)
        side = ds >> (5 - sb) if sb else None

        complete, jump, new_exec = True, None, None
        x, y = self.x, self.y
        strobe, r, tx, crc_feed_ok, phase_toggle = 0, 0, self.last, 0, 0
        pipe_err = False
        # cells as seen by instructions that read them (tx = LAST; strobe only
        # for a completing `in ... pipe` or `bit strobe, lut`)
        pre = self.snapshot()            # cells always see start-of-tick state

        def live_cells(strobe_flag):
            return self.cells(pins, pre['last'], strobe_flag, pre)[0]
        pin_in = rotr(pins, c.in_base)
        pull_thr = c.pull_thresh or 32
        push_thr = c.push_thresh or 32

        def flag_idx(idx, rel):
            return (idx & 4) | ((idx + c.engine_id) & 3) if rel else idx

        if op == isa.OP["jmp"]:
            cond, addr = a >> 7, a & 127
            taken = {
                0: True, 1: x == 0, 2: x != 0, 3: y == 0, 4: y != 0,
                5: x != y, 6: x < y, 7: bool((pins >> c.jmp_pin) & 1),
                8: self.osrc < pull_thr, 9: bool(self.runhit), 10: bool(self.crcok()),
                11: bool(self.timeout), 12: bool(self.late),
                13: bool((flags >> c.flag_sel) & 1), 14: bool(live_cells(0)[0]),
                15: bool(tx_empty),
            }[cond]
            if cond == 2:
                self.x = (x - 1) & M16
            if cond == 4:
                self.y = (y - 1) & M16
            if cond == 12:
                self.late = 0
            if cond == 9:
                self.runhit = 0
            if taken:
                jump = addr

        elif op == isa.OP["wait"]:
            pol, src, t, idx = a >> 10, (a >> 7) & 7, (a >> 6) & 1, a & 63
            pbit = (pin_in >> (idx & 31)) & 1
            pprev = (rotr(prev, c.in_base) >> (idx & 31)) & 1
            if src == 0:
                cnd = ((pins >> idx) & 1 if idx < 32 else 0) == pol
            elif src == 1:
                cnd = pbit == pol
            elif src == 2:
                cnd = ((flags >> (idx & 7)) & 1) == pol
            elif src == 3:
                cnd = live_cells(0)[idx & 3] == pol
            elif src == 4:
                cnd = (pprev == 0 and pbit == 1) if pol else (pprev == 1 and pbit == 0)
            elif src == 5:
                cnd = pprev != pbit
            elif src == 6:
                cnd = int((now & 63) == idx) == pol
            else:
                cnd = int(not tx_empty) == pol
            if cnd:
                self.timeout = 0
            elif t and y == 0:
                self.timeout = 1
            elif t:
                self.y = (y - 1) & M16
                complete = False
            else:
                complete = False

        elif op == isa.OP["in_"]:
            src, n = a >> 8, ((a >> 3) & 31) or 32
            pipe = (a >> 2) & 1
            if pipe and n != 1:
                pipe_err = True
            elif c.autopush and self.isrc + n >= push_thr and rx_full:
                complete = False
            else:
                if src == 6:
                    o = live_cells(pipe)
                    lutv = o[0] | o[1] << 1 | o[2] << 2 | o[3] << 3
                else:
                    lutv = 0
                v = [pin_in, x, y, 0, self.isr, self.osr, lutv, self.crc][src] & nmask(n)
                if pipe:
                    strobe, r, crc_feed_ok = 1, v & 1, (c.crc_feed >> 1) & 1
                if c.in_right:
                    self.isr = ((self.isr >> n) | (v << (32 - n))) & M32 if n < 32 else v
                else:
                    self.isr = ((self.isr << n) | v) & M32 if n < 32 else v
                self.isrc = min(32, self.isrc + n)
                if c.autopush and self.isrc >= push_thr:
                    fx.update(rx_push=1, rx_data=self.isr)
                    self.isr = self.isrc = 0

        elif op == isa.OP["out"]:
            dst, n = a >> 8, ((a >> 3) & 31) or 32
            pipe = (a >> 2) & 1
            if pipe and n != 1:
                pipe_err = True
            elif c.autopull and self.osrc >= pull_thr and tx_empty:
                complete = False
            else:
                if c.autopull and self.osrc >= pull_thr:
                    self.osr, self.osrc = tx_head, 0
                    fx["tx_pop"] = 1
                if c.out_right:
                    v = self.osr & nmask(n)
                    self.osr = self.osr >> n if n < 32 else 0
                else:
                    v = self.osr >> (32 - n)
                    self.osr = (self.osr << n) & M32 if n < 32 else 0
                self.osrc = min(32, self.osrc + n)
                if pipe:
                    strobe, r, tx, crc_feed_ok = 1, v & 1, v & 1, c.crc_feed & 1
                if dst == 0:
                    self.odr = write_window(self.odr, c.out_base, c.out_count, v)
                elif dst == 1:
                    self.x = v & M16
                elif dst == 2:
                    self.y = v & M16
                elif dst == 4:
                    self.oer = write_window(self.oer, c.out_base, c.out_count, v)
                elif dst == 5:
                    jump = v & 127
                elif dst == 6:
                    self.isr, self.isrc = v, n
                elif dst == 7:
                    new_exec = v & 0xFFFFF

        elif op == isa.OP["pushpull"]:
            is_pull, iff, blk = a >> 10, (a >> 9) & 1, (a >> 8) & 1
            if not is_pull:
                if iff and self.isrc < push_thr:
                    pass
                elif rx_full and blk:
                    complete = False
                else:
                    if not rx_full:
                        fx.update(rx_push=1, rx_data=self.isr)
                    self.isr = self.isrc = 0
            else:
                if iff and self.osrc < pull_thr:
                    pass
                elif tx_empty and blk:
                    complete = False
                else:
                    if tx_empty:
                        self.osr = x
                    else:
                        self.osr = tx_head
                        fx["tx_pop"] = 1
                    self.osrc = 0

        elif op == isa.OP["mov"]:
            dst, mop, src = a >> 8, (a >> 6) & 3, (a >> 3) & 7
            v = [pin_in, x, y, 0, now, self.status(tx_empty, rx_full), self.isr, self.osr][src]
            v = [v, ~v & M32, bitrev32(v), (v + 1) & M32][mop]
            if dst == 0:
                self.odr = write_window(self.odr, c.out_base, c.out_count, v)
            elif dst == 1:
                self.x = v & M16
            elif dst == 2:
                self.y = v & M16
            elif dst == 3:
                self.dl = v & M16
            elif dst == 4:
                new_exec = v & 0xFFFFF
            elif dst == 5:
                jump = v & 127
            elif dst == 6:
                self.isr, self.isrc = v, 0
            else:
                self.osr, self.osrc = v, 0

        elif op == isa.OP["set"]:
            dst, d = a >> 8, a & 255
            if dst == 0:
                self.odr = write_window(self.odr, c.set_base, c.set_count, d)
            elif dst == 1:
                self.x = d
            elif dst == 2:
                self.y = d
            elif dst == 3:
                self.oer = write_window(self.oer, c.set_base, c.set_count, d)
            elif dst == 4:
                self.x = (x & 0xFF) | (d << 8)
            elif dst == 5:
                self.y = (y & 0xFF) | (d << 8)
            elif dst == 6:
                if d & 1:
                    self.timeout = 0
                if d & 2:
                    self.late = 0
            else:
                self.err = self.halt = 1
                complete = False

        elif op == isa.OP["flag"]:
            mode, rel, idx = (a >> 9) & 3, (a >> 8) & 1, a & 7
            i = flag_idx(idx, rel)
            fl = (flags >> i) & 1
            if mode == 0:
                fx["fset"] = 1 << i
            elif mode == 1:
                fx["fclr"] = 1 << i
            elif mode == 2:
                if not self.armed:
                    fx["fset"] = 1 << i
                    self.armed = 1
                    complete = False
                elif fl:
                    complete = False
            else:
                if fl:
                    fx["fclr"] = 1 << i
                else:
                    complete = False

        elif op == isa.OP["tick"]:
            wt, mode, imm = a >> 10, (a >> 8) & 3, a & 255
            if not self.armed:
                base = self.dl if mode in (0, 2) else now
                inc = imm if mode < 2 else x
                self.dl = (base + inc) & M16
                if wt:
                    d = sext(self.dl - (now + 1), 16)
                    if d < 0:
                        self.late = 1
                        phase_toggle = 1
                    elif d > 0:
                        self.armed = 1
                        complete = False
                    else:
                        phase_toggle = 1
            elif ((now + 1) & M16) != self.dl:
                complete = False
            else:
                phase_toggle = 1

        elif op == isa.OP["alu"]:
            aop, rsel, imm = a >> 8, (a >> 7) & 1, a & 127
            r, o = (y, x) if rsel else (x, y)
            res = [r + sext(imm, 7), r & imm, r | imm, r ^ imm,
                   r << (imm & 15), r >> (imm & 15), r + o, r - o][aop] & M16
            if rsel:
                self.y = res
            else:
                self.x = res

        elif op == isa.OP["bit"]:
            unit, ctl = (a >> 8) & 7, a & 255
            if unit == 0:
                if ctl & 1:
                    self.crc = c.crc_init & self.crc_mask()
                if ctl & 2:
                    self.crc_en = 0
                if ctl & 4:
                    self.crc_en = 1
            elif unit == 1:
                if ctl & 1:
                    self.run = 0
                if ctl & 2:
                    self.runhit = 0
            elif unit == 2:
                if ctl & 2:
                    strobe, r = 1, live_cells(1)[0]
                else:
                    strobe, r, tx = 1, ctl & 1, ctl & 1
            elif unit == 3:
                self.force = ctl & 3
            else:
                self.err = self.halt = 1
                complete = False

        else:
            self.err = self.halt = 1
            complete = False

        if pipe_err:
            self.err = self.halt = 1
            complete = False
            strobe = 0

        # ---- bit pipe updates (cells use pre-tick state and this tick's tx/strobe)
        if not complete:
            strobe, phase_toggle = 0, 0
            tx = pre['last']
        _, f = self.cells(pins, tx, strobe, pre)
        newq = pre['q']
        for k in range(4):
            if not ((c.cell_ce >> k) & 1) or strobe:
                newq = (newq & ~(1 << k)) | (f[k] << k)
        if strobe:
            if c.run_n:
                qual = (r == self.last) if c.run_mode >= 2 else (r == (c.run_mode & 1))
                cnt = self.run + 1 if qual else (1 if c.run_mode >= 2 else 0)
                if cnt == c.run_n:
                    self.runhit, self.run = 1, 0
                else:
                    self.run = cnt & 15
            if crc_feed_ok and self.crc_en:
                w = c.crc_wm1 + 1
                fb = ((self.crc >> (w - 1)) & 1) ^ r
                self.crc = ((self.crc << 1) ^ (c.crc_poly if fb else 0)) & self.crc_mask()
            self.last = r
        self.q = newq
        if phase_toggle:
            self.phase ^= 1

        if side is not None:
            self.odr = write_window(self.odr, c.side_base, sb, side)

        if complete:
            self.armed = 0
            self.dcnt = delay
            self.exec_pending = 0
            if new_exec is not None:
                self.exec_pending, self.exec_word = 1, new_exec
            if jump is not None:
                self.pc = jump
            elif from_exec:
                pass
            elif self.pc == c.wrap_top:
                self.pc = c.wrap_bottom
            else:
                self.pc = (self.pc + 1) & 127
        return fx


class Fifo:
    def __init__(self, depth=4):
        self.q, self.depth = deque(), depth

    @property
    def empty(self):
        return not self.q

    @property
    def full(self):
        return len(self.q) >= self.depth

    @property
    def head(self):
        return self.q[0] if self.q else 0


class EngineHarness:
    """Model of src/rosetta_engine_tb.v."""

    def __init__(self, cfg=None, program=None):
        self.eng = Engine(cfg or Config())
        if program is not None:
            for i, w in enumerate(program.words):
                self.eng.imem[program.origin + i] = w
            self.eng.cfg.side_bits = program.side_bits
            self.eng.cfg.wrap_bottom = program.wrap_bottom
            self.eng.cfg.wrap_top = program.wrap_top
            self.eng.cfg.start_pc = program.origin
            self.eng.pc = program.origin
        self.tx, self.rx = Fifo(), Fifo()
        self.flags = 0
        self.sync1 = self.sync2 = 0

    def clock(self, pads, host_tx_push=None, host_rx_pop=False, host_fset=0, host_fclr=0,
              restart=False):
        e = self.eng
        tx_full_at_start = self.tx.full  # FIFO push is judged on start-of-cycle state
        if restart:  # restart has priority over execution (SEMANTICS.md §6)
            e.restart()
            fx = dict(tx_pop=0, rx_push=0, rx_data=0, fset=0, fclr=0)
        else:
            fx = e.clock(self.sync2, self.flags, self.tx.empty, self.tx.head, self.rx.full)
        self.sync2, self.sync1 = self.sync1, pads & PIN_MASK
        if fx["tx_pop"]:
            self.tx.q.popleft()
        if host_rx_pop and not self.rx.empty:
            self.rx.q.popleft()
        if fx["rx_push"]:
            self.rx.q.append(fx["rx_data"])
        if host_tx_push is not None and not tx_full_at_start:
            self.tx.q.append(host_tx_push & M32)
        self.flags = ((self.flags & ~(fx["fclr"] | host_fclr)) | fx["fset"] | host_fset) & 0xFF
        return fx
