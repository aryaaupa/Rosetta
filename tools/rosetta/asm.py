"""Rosetta assembler (v0.3).

Syntax is close to RP2040 PIO assembly. One instruction per line:

    label:  out pins, 1 pipe  side 1 [3]   ; comment

Directives: .program NAME, .origin N, .side_set N, .define NAME VALUE,
            .wrap_target, .wrap
See docs/SEMANTICS.md for what each instruction does.

Usage: python -m rosetta.asm prog.ros [-o prog.hex] [--json prog.json]
"""
import json
import re
import sys
from dataclasses import dataclass, field

from . import isa


class AsmError(Exception):
    pass


@dataclass
class Program:
    name: str = "main"
    origin: int = 0
    side_bits: int = 0
    wrap_bottom: int = None
    wrap_top: int = None
    words: list = field(default_factory=list)
    labels: dict = field(default_factory=dict)
    source_lines: list = field(default_factory=list)  # (addr, text)

    def to_json(self):
        return dict(name=self.name, origin=self.origin, side_bits=self.side_bits,
                    wrap_bottom=self.wrap_bottom, wrap_top=self.wrap_top,
                    words=self.words, labels=self.labels)


def _strip(line):
    for c in (";", "//"):
        i = line.find(c)
        if i >= 0:
            line = line[:i]
    return line.strip()


class Assembler:
    def __init__(self, text, defines=None, origin=0):
        self.text = text
        self.defines = dict(defines or {})
        self.origin = origin

    # ---- value parsing -------------------------------------------------
    def num(self, tok, lineno):
        tok = tok.strip()
        if tok in self.defines:
            return int(self.defines[tok])
        if tok in self.prog.labels:
            return self.prog.labels[tok]
        try:
            return int(tok, 0)
        except ValueError:
            raise AsmError(f"line {lineno}: bad number or unknown symbol '{tok}'")

    # ---- main ----------------------------------------------------------
    def assemble(self):
        self.prog = Program(origin=self.origin)
        if not isinstance(self.origin, int) or not 0 <= self.origin < 128:
            raise AsmError("origin must be 0..127")
        lines = self.text.splitlines()
        # pass 1: directives that affect layout, and labels
        pending = []
        addr = 0
        for lineno, raw in enumerate(lines, 1):
            line = _strip(raw)
            if not line:
                continue
            while True:
                m = re.match(r"^([A-Za-z_]\w*):\s*(.*)$", line)
                if not m:
                    break
                if m.group(1) in self.prog.labels:
                    raise AsmError(f"line {lineno}: duplicate label {m.group(1)}")
                self.prog.labels[m.group(1)] = self.prog.origin + addr
                line = m.group(2).strip()
            if not line:
                continue
            if line.startswith("."):
                parts = line.split()
                d = parts[0]
                arity = {".program": 1, ".origin": 1, ".side_set": 1,
                         ".define": 2, ".wrap_target": 0, ".wrap": 0}
                if d not in arity:
                    raise AsmError(f"line {lineno}: unknown directive {d}")
                if len(parts) != arity[d] + 1:
                    raise AsmError(f"line {lineno}: {d} expects {arity[d]} operand(s)")
                if d == ".program":
                    self.prog.name = parts[1]
                elif d == ".origin":
                    if addr or self.prog.labels:
                        raise AsmError(f"line {lineno}: .origin must precede labels and instructions")
                    origin = self.num(parts[1], lineno)
                    if not 0 <= origin < 128:
                        raise AsmError(f"line {lineno}: origin must be 0..127")
                    self.prog.origin = origin
                elif d == ".side_set":
                    if addr:
                        raise AsmError(f"line {lineno}: .side_set must precede instructions")
                    n = self.num(parts[1], lineno)
                    if not 0 <= n <= 3:
                        raise AsmError(f"line {lineno}: .side_set must be 0..3")
                    self.prog.side_bits = n
                elif d == ".define":
                    self.defines[parts[1]] = self.num(parts[2], lineno)
                elif d == ".wrap_target":
                    self.prog.wrap_bottom = self.prog.origin + addr
                elif d == ".wrap":
                    if addr == 0:
                        raise AsmError(f"line {lineno}: .wrap before any instruction")
                    self.prog.wrap_top = self.prog.origin + addr - 1
                continue
            pending.append((lineno, line, addr))
            addr += 1
        if not pending:
            raise AsmError("program must contain at least one instruction")
        if self.prog.origin + addr > 128:
            raise AsmError("program does not fit in 128 words")
        # pass 2: encode
        for lineno, line, addr in pending:
            w = self.encode(line, lineno)
            self.prog.words.append(w)
            self.prog.source_lines.append((self.prog.origin + addr, line))
        if self.prog.wrap_bottom is None:
            self.prog.wrap_bottom = self.prog.origin
        if self.prog.wrap_top is None:
            self.prog.wrap_top = self.prog.origin + len(self.prog.words) - 1
        if not (self.prog.origin <= self.prog.wrap_bottom <= self.prog.wrap_top
                < self.prog.origin + len(self.prog.words)):
            raise AsmError("wrap range must be ordered and inside the assembled program")
        return self.prog

    def encode(self, line, lineno):
        # suffixes: [delay] and side N
        delay = 0
        m = re.search(r"\[([^\]]+)\]\s*$", line)
        if m:
            delay = self.num(m.group(1), lineno)
            line = line[:m.start()].strip()
        side = None
        m = re.search(r"\bside\s+(\S+)\s*$", line)
        if m:
            side = self.num(m.group(1), lineno)
            line = line[:m.start()].strip()
        sb = self.prog.side_bits
        max_delay = (1 << (5 - sb)) - 1
        if not 0 <= delay <= max_delay:
            raise AsmError(f"line {lineno}: delay {delay} out of range 0..{max_delay}")
        if side is None and sb:
            raise AsmError(f"line {lineno}: .side_set is in use, so every instruction needs "
                           f"'side N' (side-set drives the pins on every instruction)")
        if side is not None:
            if sb == 0:
                raise AsmError(f"line {lineno}: 'side' used but .side_set is 0")
            if not 0 <= side < (1 << sb):
                raise AsmError(f"line {lineno}: side value out of range")
        ds = ((side or 0) << (5 - sb)) | delay if sb else delay
        op, args = self.encode_op(line, lineno)
        return isa.word(op, ds, args)

    def encode_op(self, line, lineno):
        parts = line.split(maxsplit=1)
        mnem, rest = parts[0], parts[1] if len(parts) > 1 else ""
        mnem = mnem.lower()
        rest = rest.strip()
        toks = [t for t in re.split(r"[,\s]+", rest) if t]
        err = lambda msg: AsmError(f"line {lineno}: {msg}: '{line}'")

        def lookup(table, key, what):
            if key not in table:
                raise err(f"unknown {what} '{key}'")
            return table[key]

        if mnem == "nop":
            if toks:
                raise err("nop takes no operands")
            return isa.OP["mov"], (2 << 8) | (0 << 6) | (2 << 3)
        if mnem == "jmp":
            if len(toks) == 1:
                cond, target = "", toks[0]
            elif len(toks) == 2:
                cond, target = toks
            else:
                raise err("expected 'jmp [cond,] target'")
            a = self.num(target, lineno)
            if not 0 <= a < 128:
                raise err("jump target out of range")
            return isa.OP["jmp"], (lookup(isa.JMP_COND, cond, "condition") << 7) | a
        if mnem == "wait":
            t = 0
            if toks and toks[-1] == "timeout":
                t = 1
                toks = toks[:-1]
            if toks and toks[0] in ("0", "1"):
                pol = int(toks[0])
                toks = toks[1:]
            else:
                pol = 1
            if not 1 <= len(toks) <= 2:
                raise err("expected 'wait [pol,] source [index] [timeout]'")
            src = lookup(isa.WAIT_SRC, toks[0], "wait source")
            idx = self.num(toks[1], lineno) if len(toks) > 1 else 0
            if not 0 <= idx < 64:
                raise err("wait index out of range")
            return isa.OP["wait"], (pol << 10) | (src << 7) | (t << 6) | idx
        if mnem in ("in", "out"):
            b = 0
            if toks and toks[-1] == "pipe":
                b = 1
                toks = toks[:-1]
            if len(toks) != 2:
                raise err(f"expected '{mnem} src, count'")
            table = isa.IN_SRC if mnem == "in" else isa.OUT_DST
            sel = lookup(table, toks[0], "source" if mnem == "in" else "destination")
            n = self.num(toks[1], lineno)
            if not 1 <= n <= 32:
                raise err("bit count must be 1..32")
            op = isa.OP["in_"] if mnem == "in" else isa.OP["out"]
            return op, (sel << 8) | ((n & 31) << 3) | (b << 2)
        if mnem in ("push", "pull"):
            iff, blk = 0, 1
            for t in toks:
                if t in ("iffull", "ifempty"):
                    if (t == "iffull") != (mnem == "push"):
                        raise err(f"'{t}' does not apply to {mnem}")
                    iff = 1
                elif t == "block":
                    blk = 1
                elif t == "noblock":
                    blk = 0
                else:
                    raise err(f"unknown option '{t}'")
            return isa.OP["pushpull"], ((mnem == "pull") << 10) | (iff << 9) | (blk << 8)
        if mnem == "mov":
            if len(toks) != 2:
                raise err("expected 'mov dst, [op]src'")
            dst = lookup(isa.MOV_DST, toks[0], "mov destination")
            src = toks[1]
            op = 0
            for prefix in ("::", "++", "!", "~"):
                if src.startswith(prefix):
                    op = isa.MOV_OP[prefix]
                    src = src[len(prefix):]
                    break
            return isa.OP["mov"], (dst << 8) | (op << 6) | (lookup(isa.MOV_SRC, src, "mov source") << 3)
        if mnem == "set":
            if len(toks) != 2:
                raise err("expected 'set dst, value'")
            dst = lookup(isa.SET_DST, toks[0], "set destination")
            v = self.num(toks[1], lineno)
            if not 0 <= v < 256:
                raise err("set value must be 0..255")
            return isa.OP["set"], (dst << 8) | v
        if mnem == "flag":
            rel = 0
            if toks and toks[-1] == "rel":
                rel = 1
                toks = toks[:-1]
            if len(toks) != 2:
                raise err("expected 'flag mode idx [rel]'")
            idx = self.num(toks[1], lineno)
            if not 0 <= idx < 8:
                raise err("flag index must be 0..7")
            return isa.OP["flag"], (lookup(isa.FLAG_MODE, toks[0], "flag mode") << 9) | (rel << 8) | idx
        if mnem == "tick":
            w = 0
            if toks and toks[-1] == "wait":
                w = 1
                toks = toks[:-1]
            if not toks:
                return isa.OP["tick"], (w << 10)  # dl+0
            if len(toks) != 1:
                raise err("expected 'tick dl+N|now+N|dl+x|now+x [, wait]'")
            m = re.match(r"^(dl|now)\+(.+)$", toks[0])
            if not m:
                raise err("expected 'dl+...' or 'now+...'")
            base = 0 if m.group(1) == "dl" else 1
            if m.group(2) == "x":
                mode, imm = base + 2, 0
            else:
                mode, imm = base, self.num(m.group(2), lineno)
                if not 0 <= imm < 256:
                    raise err("tick increment must be 0..255 (use x for more)")
            return isa.OP["tick"], (w << 10) | (mode << 8) | imm
        if mnem in ("add", "sub", "and", "or", "xor", "shl", "shr"):
            if len(toks) != 2 or toks[0] not in ("x", "y"):
                raise err(f"expected '{mnem} x|y, value'")
            dst = 0 if toks[0] == "x" else 1
            other = toks[1]
            if other in ("x", "y"):
                if other == toks[0] or mnem not in ("add", "sub"):
                    raise err("register operand must be the other register, with add/sub")
                op = isa.ALU_OP["addr" if mnem == "add" else "subr"]
                return isa.OP["alu"], (op << 8) | (dst << 7)
            v = self.num(other, lineno)
            if mnem in ("add", "sub"):
                if mnem == "sub":
                    v = -v
                if not -64 <= v <= 63:
                    raise err("add/sub immediate must be -64..63")
                return isa.OP["alu"], (0 << 8) | (dst << 7) | (v & 0x7F)
            if mnem in ("shl", "shr"):
                if not 0 <= v <= 15:
                    raise err("shift must be 0..15")
            elif not 0 <= v < 128:
                raise err("immediate must be 0..127")
            return isa.OP["alu"], (isa.ALU_OP[mnem] << 8) | (dst << 7) | v
        if mnem == "bit":
            if len(toks) != 2:
                raise err("expected 'bit unit, ctl'")
            v = self.num(toks[1], lineno)
            if not 0 <= v < 256:
                raise err("ctl must be 0..255")
            return isa.OP["bit"], (lookup(isa.BIT_UNIT, toks[0], "bit unit") << 8) | v
        raise err(f"unknown instruction '{mnem}'")


def assemble(text, defines=None, origin=0):
    """Assemble `text`. `origin` places the program (e.g. 32*b for bank b);
    a .origin directive in the source overrides it."""
    return Assembler(text, defines, origin).assemble()


def main(argv=None):
    import argparse
    def define_arg(text):
        name, separator, value = text.partition("=")
        if not separator or not re.fullmatch(r"[A-Za-z_]\w*", name):
            raise argparse.ArgumentTypeError("define must be NAME=VALUE")
        try:
            return name, int(value, 0)
        except ValueError:
            raise argparse.ArgumentTypeError(f"invalid integer in define '{text}'") from None

    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("src")
    ap.add_argument("-o", "--hex")
    ap.add_argument("--json")
    ap.add_argument("-D", action="append", default=[], type=define_arg, help="NAME=VALUE")
    a = ap.parse_args(argv)
    defs = dict(a.D)
    try:
        with open(a.src) as source:
            p = assemble(source.read(), defs)
    except (AsmError, OSError) as e:
        print(f"{a.src}: {e}", file=sys.stderr)
        return 1
    if a.hex:
        with open(a.hex, "w") as f:
            f.writelines(f"{w:05x}\n" for w in p.words)
    if a.json:
        with open(a.json, "w") as f:
            json.dump(p.to_json(), f, indent=1)
    if not a.hex and not a.json:
        for (addr, text), w in zip(p.source_lines, p.words):
            print(f"{addr:3d}  {w:05x}  {text}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
