"""Small, reproducible bit-pipe benchmark using the cycle-accurate model.

Run from the repo root: python tools/benchmark.py
No simulator or external packages are needed.
"""
from pathlib import Path
from rosetta.asm import assemble
from rosetta.model import Config, EngineHarness

ROOT = Path(__file__).resolve().parents[1]
PIN = 13

PIPE = """
.wrap_target
    out null, 1 pipe
.wrap
"""

SOFTWARE = """
.wrap_target
    out x, 1
    jmp !x, toggle
    jmp emit
toggle:
    xor y, 1
emit:
    mov pins, y
.wrap
"""


def lut(fn):
    return sum(int(fn(i & 1, (i >> 1) & 1, (i >> 2) & 1)) << i
               for i in range(8))


def nrzi_reference(bits):
    q = 0
    result = []
    for bit in bits:
        q ^= 1 - bit
        result.append(q)
    return result


def measure(source, cfg, bits):
    program = assemble(source)
    h = EngineHarness(cfg, program)
    # Identical initial conditions: payload already loaded, initial NRZI J = 0.
    # Excludes FIFO, setup, framing, stuffing and packet CRC overhead.
    h.eng.osr = sum(bit << i for i, bit in enumerate(bits))
    cycles, samples = [], []
    for _ in bits:
        for elapsed in range(1, 33):
            h.clock(0)
            assert not (h.eng.err or h.eng.halt or h.eng.late)
            if h.eng.pc == program.wrap_bottom:
                break
        else:
            raise AssertionError("NRZI kernel did not complete")
        cycles.append(elapsed)
        samples.append((h.eng.pins_visible() >> PIN) & 1)
    assert samples == nrzi_reference(bits), (samples, bits)
    return dict(words=len(program.words), cycles=cycles, samples=samples)


def compare(bits):
    if not bits or len(bits) > 32 or any(b not in (0, 1) for b in bits):
        raise ValueError("expected 1–32 binary bits")
    # LUT0 receives TX and its own registered state; update on strobe.
    pipe_cfg = Config(cell_tt=lut(lambda bit, q, _: q if bit else 1 - q),
                      cell_sel=4 << 3, cell_reg=1, cell_ce=1,
                      ovr0=0x80 | PIN)
    sw_cfg = Config(out_base=PIN, out_count=1)
    return measure(PIPE, pipe_cfg, bits), measure(SOFTWARE, sw_cfg, bits)


def main():
    bits = [0, 1, 1, 0, 0, 1, 0, 1] * 4
    print("NRZI bit kernel (model, preloaded 32-bit payload)")
    print("mode       words  ticks/bit  total ticks")
    for name, result in zip(("bit pipe", "software"), compare(bits)):
        cycles = result["cycles"]
        print(f"{name:10} {result['words']:5}  {min(cycles)}..{max(cycles):<6} {sum(cycles):5}")
    print("\nFirmware footprint (assembled words; one bank = 32 words)")
    for path in sorted((ROOT / "firmware").glob("*.ros")):
        words = len(assemble(path.read_text()).words)
        print(f"{path.stem:16} {words:2}/64 words ({(words + 31) // 32} bank(s))")
    print("\nThis compares two Rosetta kernels, not measured RP2040 throughput.")


if __name__ == "__main__":
    main()
