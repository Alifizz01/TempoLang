"""Checks for Tempo. Run:  python test_tempo.py   (plain asserts, no framework; exit 0 = all passed)"""
import os
from tempo import JitBackend, PyBackend, parse

HERE = os.path.dirname(os.path.abspath(__file__))
DEMO = parse(open(os.path.join(HERE, "demo.tempo"), encoding="utf-8").read())

SCRIPT = """
signal a: f64 = 1
signal b: i32 = 0
signal c: u8 = 0
signal flag: bool = 0
every 3 ms offset 2 ms budget 7.5 us task t3:
    repeat 3:
        a = a * 0.9 + 0.8
    when a > 5:
        when b < 4:
            b = b + 1
        else:
            b = 0
    else:
        c = c + 1
every 4 ms offset 1 ms task t4:
    flag = a > 7
    let q = sqrt(a) + abs(-a)
    a = a - q * 0.001
can 0x123 every 6 ms offset 5 ms: a as u16 scale 0.5, b as u8, c as u8
"""


def run(backend, prog, chunks):
    be = backend(prog)
    for n in chunks:
        be.run(n)
    return be


def same(prog, chunks):                              # JIT == Python reference, bit for bit
    j, p = run(JitBackend, prog, chunks), run(PyBackend, prog, chunks)
    assert j.signals() == p.signals(), (j.signals(), p.signals())
    assert j.frames() == p.frames(), (j.frames(), p.frames())
    return j


def expected(n, period, offset):                     # ticks t in [0, n) with t % period == offset
    return (n - offset + period - 1) // period if n > offset else 0


# (a) demo: JIT == Python, also when run in uneven chunks (counters carry state across calls)
same(DEMO, [60000])
same(DEMO, [7, 993, 59000])

# (b) offsets, budgets, nested when/else, repeat, CAN offset
prog = parse(SCRIPT)
assert [(t[0], t[1], t[2]) for t in prog["tasks"]] == [(3, 2, 7.5), (4, 1, 4000.0)]
j = same(prog, [5000]); same(prog, [1, 2, 4997])
assert j.frames()[0][0] == expected(5000, 6, 5) and j.signals()["b"] > 0 and j.signals()["c"] > 0   # both branches ran

# (c) profiled kernel: same signals as the fast kernel, activations as expected
fast, prof = run(JitBackend, prog, [5000]), JitBackend(prog)
prof.run_prof(5000)
assert prof.signals() == fast.signals() and prof.frames() == fast.frames()
acts = [r[2] for r in prof.stats()]
assert acts == [expected(5000, 3, 2), expected(5000, 4, 1), expected(5000, 6, 5)], acts
d = JitBackend(DEMO); d.run_prof(60000)
assert [r[2] for r in d.stats()] == [60000, 6000, 600, 600, 3000]

# (d) budget 0 us: every activation misses
z = JitBackend(parse("signal x: f64 = 0\nevery 2 ms budget 0 us task t:\n    x = x + 1\n"))
z.run_prof(100)
(row,) = z.stats()
assert row[2] == 50 and row[6] == 50, row

# (e) parser rejects offset >= period
for bad in ("every 5 ms offset 5 ms task t:\n    x = 1\n", "can 0x1 every 5 ms offset 7 ms: x as u8\n"):
    try:
        parse("signal x: f64 = 0\n" + bad)
    except SyntaxError as e:
        assert "offset" in str(e)
    else:
        raise AssertionError("offset >= period accepted")

# (f) Cortex-M4 object: ARM ELF (e_machine 40) that defines tempo_tick; skipped without llvmlite ARM support
try:
    JitBackend(DEMO, os.path.join(HERE, "build", "test_m4.o"), "cortex-m4")
except RuntimeError as e:                   # llvmlite raises this when the target is missing
    print("skipping cortex-m4 test:", e)
else:
    o = open(os.path.join(HERE, "build", "test_m4.o"), "rb").read()
    assert o[:4] == b"ELF" and o[18] == 40 and b"tempo_tick" in o, "not an ARM object defining tempo_tick"

# (g) rc.tempo: I/O signals, sim task, restrictions
RC = parse(open(os.path.join(HERE, "rc.tempo"), encoding="utf-8").read())
assert RC["inputs"] == {"volts": 3} and RC["outputs"] == {"drive": 8, "ok": 10} and RC["sim"] == {"rc"}
j = same(RC, [2000])
assert abs(j.signals()["volts"] - 2.0) < 0.01, j.signals()
assert j.signals()["ok"] == 1.0
same(RC, [1, 1999])
HEAD = "input volts: adc PA1\nsignal x: f64 = 0\n"
for bad, word in ((HEAD + "every 1 ms task t:\n    volts = 1\n", "read-only"), ("input v: adc PA0\n", "button"), ("output d: pwm PA5\n", "PA8..PA11"),
                  ("input v: pwm PA8\n", "adc"), ("output d: pwm PA12\n", "PA8..PA11")):
    try:
        parse(bad)
    except SyntaxError as e:
        assert word in str(e), e
    else:
        raise AssertionError("accepted: " + bad)
parse(HEAD + "every 1 ms sim task t:\n    volts = 1\n")                    # a sim task may write an input
try:
    JitBackend(RC, os.path.join(HERE, "build", "test_rc_m4.o"), "cortex-m4")
except RuntimeError as e:
    print("skipping cortex-m4 rc test:", e)
else:
    o = open(os.path.join(HERE, "build", "test_rc_m4.o"), "rb").read()
    assert b"tempo_tick" in o and b"task_rc" not in o
    JitBackend({**RC, "sim": set()}, os.path.join(HERE, "build", "test_rc_m4_all.o"), "cortex-m4")
    assert o != open(os.path.join(HERE, "build", "test_rc_m4_all.o"), "rb").read(), "sim task not left out"

print("all tests passed")
