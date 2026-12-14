# Rosetta host driver for the Tiny Tapeout demo board (RP2350, MicroPython).
#
# STATUS: written against the Tiny Tapeout MicroPython SDK (ttboard) and the
# register map in docs/REGISTERS.md, but NOT yet run on hardware (the chip has
# not been fabricated). The same protocol is exercised in simulation by
# test/chip.py, which is the reference.
#
# The host SPI is bit-banged through ui_in[0..2] / uo_out[0]. This is slow but
# needs no wiring; streaming protocols at high line rates (USB) need a PIO SPI.
#
# Usage on the board:
#   import rosetta_mp as r
#   chip = r.Rosetta(clock_hz=33_000_000)
#   print(hex(chip.read(0x300F)))          # 0x52
#   r.demo_uart(chip, b"hello")            # UART on uo[2] (P13) at 115200 baud

from ttboard.demoboard import DemoBoard

HCS, HSCK, HMOSI = 0, 1, 2
ENG_CFG, ENG_BP, ENG_DATA, GLOBAL = 0x1000, 0x1800, 0x2000, 0x3000

# firmware/uart_tx.ros, assembled with tools/rosetta/asm.py (origin 0)
UART_TX = [0x60001, 0x60301, 0x40500, 0x30180, 0x40500, 0x80101, 0x60000,
           0x80200, 0x60207, 0x80400, 0x30008, 0x80200, 0x00209, 0x80400,
           0x60001, 0x80600]   # checked against the assembler by test/unit


class Rosetta:
    def __init__(self, clock_hz=33_000_000):
        self.tt = DemoBoard.get()
        self.tt.shuttle.tt_um_aryaaupa_rosetta.enable()
        self.tt.clock_project_PWM(clock_hz)
        self.clock_hz = clock_hz
        self.ui = 0b001                     # HCS_n high, HSCK low
        self.tt.ui_in.value = self.ui
        self.tt.reset_project(True)
        self.tt.reset_project(False)

    # ---- bit-banged SPI (mode 0) ------------------------------------------
    def _set(self, bit, v):
        self.ui = (self.ui & ~(1 << bit)) | (v << bit)
        self.tt.ui_in.value = self.ui

    def _byte(self, out):
        got = 0
        for i in range(7, -1, -1):
            self._set(HMOSI, (out >> i) & 1)
            got = (got << 1) | (self.tt.uo_out.value & 1)
            self._set(HSCK, 1)
            self._set(HSCK, 0)
        return got

    def _xfer(self, cmd, addr, data=(), nread=0):
        self._set(HCS, 0)
        for b in (cmd, addr >> 8, addr & 0xFF):
            self._byte(b)
        for b in data:
            self._byte(b)
        res = [self._byte(0) for _ in range(nread)]
        self._set(HCS, 1)
        return res

    def write(self, addr, data):
        self._xfer(0x02, addr, data)

    def read(self, addr, n=1):
        r = self._xfer(0x03, addr, nread=n)
        return r[0] if n == 1 else r

    # ---- engines -----------------------------------------------------------
    def load(self, words, origin=0):
        data = []
        for w in words:
            data += [w & 0xFF, (w >> 8) & 0xFF, (w >> 16) & 0x0F, 0]
        self.write(4 * origin, data)

    def configure(self, e, *, div=0, side_bits=0, out_right=1, in_right=0, autopull=0,
                  autopush=0, out_base=0, out_count=0, set_base=0, set_count=0,
                  side_base=0, in_base=0, jmp_pin=0, flag_sel=0, pull_thresh=0,
                  push_thresh=0, wrap_bottom=0, wrap_top=127, start_pc=0, pin_mask=0):
        r02 = side_bits | out_right << 2 | in_right << 3 | autopull << 4 | autopush << 5
        self.write(ENG_CFG + 0x20 * e, [div & 0xFF, div >> 8, r02, out_base, out_count,
                                        set_base, set_count, side_base, in_base, jmp_pin,
                                        flag_sel, pull_thresh, push_thresh, wrap_bottom,
                                        wrap_top, start_pc, pin_mask & 0xFF,
                                        (pin_mask >> 8) & 0xFF, (pin_mask >> 16) & 7])

    def start(self, mask):
        self.write(GLOBAL + 1, [mask])
        self.write(GLOBAL + 0, [self.read(GLOBAL) | mask])

    def counts(self, e):
        v = self.read(ENG_DATA + 0x10 * e + 8)
        return v & 7, (v >> 4) & 7

    def push(self, e, word):
        while self.counts(e)[0] >= 2:
            pass
        self.write(ENG_DATA + 0x10 * e, list(word.to_bytes(4, "little")))

    def pop(self, e):
        while self.counts(e)[1] == 0:
            pass
        b = self.read(ENG_DATA + 0x10 * e + 4, 4)
        return int.from_bytes(bytes(b), "little")


def demo_uart(chip, text, baud=115200, pin=13):
    """firmware/uart_tx.ros on engine 0. Bytes appear on P13 = uo_out[2]."""
    chip.load(UART_TX)
    chip.configure(0, set_base=pin, set_count=1, out_base=pin, out_count=1,
                   wrap_bottom=4, wrap_top=15, pin_mask=1 << pin)
    chip.push(0, round(chip.clock_hz / baud))       # ticks per bit
    chip.start(1)
    for b in text:
        chip.push(0, b)
