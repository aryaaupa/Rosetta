"""Rosetta ISA encoding tables (v0.3). Single source of truth for the assembler
and the golden model. See docs/SEMANTICS.md."""

OP = dict(jmp=0x0, wait=0x1, in_=0x2, out=0x3, pushpull=0x4, mov=0x5, set=0x6,
          flag=0x7, tick=0x8, alu=0x9, bit=0xA)

JMP_COND = {"": 0, "!x": 1, "x--": 2, "!y": 3, "y--": 4, "x!=y": 5, "x<y": 6,
            "pin": 7, "!osre": 8, "run": 9, "crcok": 10, "timeout": 11,
            "late": 12, "flag": 13, "lut": 14, "txe": 15}

WAIT_SRC = {"gpio": 0, "pin": 1, "flag": 2, "lut": 3, "edge": 4,
            "anyedge": 5, "now": 6, "txne": 7}

IN_SRC = {"pins": 0, "x": 1, "y": 2, "null": 3, "isr": 4, "osr": 5,
          "lut": 6, "crc": 7}

OUT_DST = {"pins": 0, "x": 1, "y": 2, "null": 3, "pindirs": 4, "pc": 5,
           "isr": 6, "exec": 7}

MOV_SRC = {"pins": 0, "x": 1, "y": 2, "null": 3, "now": 4, "status": 5,
           "isr": 6, "osr": 7}
MOV_DST = {"pins": 0, "x": 1, "y": 2, "dl": 3, "exec": 4, "pc": 5,
           "isr": 6, "osr": 7}
MOV_OP = {"": 0, "!": 1, "~": 1, "::": 2, "++": 3}

SET_DST = {"pins": 0, "x": 1, "y": 2, "pindirs": 3, "xhi": 4, "yhi": 5,
           "stclr": 6}

FLAG_MODE = {"set": 0, "clr": 1, "setwait": 2, "waitclr": 3}

ALU_OP = {"add": 0, "and": 1, "or": 2, "xor": 3, "shl": 4, "shr": 5,
          "addr": 6, "subr": 7}

BIT_UNIT = {"crc": 0, "run": 1, "strobe": 2, "force": 3}

# Status register bit positions
ST_TIMEOUT, ST_LATE, ST_RUNHIT, ST_CRCOK, ST_TXEMPTY, ST_RXFULL, ST_ERR, ST_HALT = range(8)


def word(op, ds, args):
    assert 0 <= op < 16 and 0 <= ds < 32 and 0 <= args < 2048
    return (op << 16) | (ds << 11) | args


def fields(w):
    return (w >> 16) & 0xF, (w >> 11) & 0x1F, w & 0x7FF
