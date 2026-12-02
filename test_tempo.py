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
    assert j.faults() == p.faults(), (j.faults(), p.faults())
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
    assert b"F_loop_open" in o and b"fault_any" in o, "fault symbols missing from the object"
    JitBackend({**RC, "sim": set()}, os.path.join(HERE, "build", "test_rc_m4_all.o"), "cortex-m4")
    assert o != open(os.path.join(HERE, "build", "test_rc_m4_all.o"), "rb").read(), "sim task not left out"

# (h) duration operator: when COND for N ms (counter of consecutive runs, need = N / period)
DUR = "signal x: f64 = 0\nsignal y: f64 = 0\nsignal z: f64 = 0\n"
j = same(parse(DUR + "every 1 ms task t:\n    x = x + 1\n    when x > 10 for 5 ms:\n        y = y + 1\n"), [20])
assert j.signals()["y"] == 6, j.signals()           # x > 10 from tick 10, 5th consecutive run is tick 14: ticks 14..19 = 6 runs
src = "every 10 ms task t:\n    x = x + 1\n    when x != 5 for 30 ms:\n        y = y + 1\n"
j = same(parse(DUR + src), [100])
# 10 runs, need 3. Runs 1-4 true: block runs in run 3 and 4. Run 5 false, counter restarts. Runs 6-10 true: block in runs 8, 9, 10. y = 5.
assert j.signals()["y"] == 5, j.signals()
j = same(parse(DUR + "every 1 ms task t:\n    x = x + 1\n    when x > 3 for 2 ms:\n        y = y + 1\n    else:\n        z = z + 1\n"), [10])
assert (j.signals()["y"], j.signals()["z"]) == (6, 4), j.signals()    # x > 3 from run 4; block from run 5 (6 runs); else in runs 1-4

# (i) faults and safe state
FAULTS = """
signal a: f64 = 0
signal n: f64 = 0
output o1: pwm PA8 safe 0.25
output o2: pwm PA9
fault f1
fault f2
every 1 ms task t:
    n = n + 1
    a = a + 0.5
    o1 = 0.9
    o2 = 0.8
    repeat 2:
        when n >= 10:
            raise f1
can 0x10 every 1 ms: o1 as u8 scale 0.25, o2 as u8, n as u8
"""
fp = parse(FAULTS)
assert fp["faults"] == ["f1", "f2"] and fp["safe"] == {"o1": 0.25, "o2": 0.0}
j = same(fp, [1000])
assert j.faults() == {"f1": 9, "f2": None}, j.faults()        # n reaches 10 in tick 9; later raises keep the first tick
same(fp, [7, 993])
s = j.signals()
assert s["o1"] == 0.25 and s["o2"] == 0.0 and s["a"] == 500.0 and s["n"] == 1000.0, s     # outputs forced, other signals untouched
assert j.frames()[0][1][:3] == bytes([1, 0, 232]), j.frames()  # the frame of the last tick carries the forced values (1000 mod 256 = 232)
for be in (JitBackend(fp), PyBackend(fp)):
    be.run(9); assert be.faults() == {"f1": None, "f2": None} and be.signals()["o1"] == 0.9 and be.frames()[0][1][:3] == bytes([3, 0, 9])
    be.run(1); assert be.faults()["f1"] == 9 and be.signals()["o1"] == 0.25 and be.frames()[0][1][:3] == bytes([1, 0, 10])
    be.set("a", 7); assert be.signals()["a"] == 7.0
    try: be.set("nope", 1)
    except KeyError: pass
    else: raise AssertionError("set of an unknown signal accepted")
pj = JitBackend(fp); pj.run_prof(1000)
assert pj.signals() == j.signals() and pj.faults() == j.faults() and pj.frames() == j.frames()   # profiled kernel == fast kernel

# (j) rc.tempo with faults: nothing wrong, wire pulled, unreachable target
def rc_run(backend, name, val, n_before, n_after):
    be = backend(RC); be.run(n_before)
    if name: be.set(name, val)
    be.run(n_after); return be
for backend in (JitBackend, PyBackend):
    be = rc_run(backend, None, 0, 2000, 0); s = be.signals()
    assert abs(s["volts"] - 2.0) < 0.01 and s["ok"] == 1.0 and be.faults() == {"loop_open": None}, (s, be.faults())
    be = rc_run(backend, "wire_off", 1, 1000, 500); s = be.signals()
    # volts reads 1.07 from the end of tick 1000; the error is above 0.2 V from tick 1001; the 200th run in a row is tick 1200
    assert be.faults() == {"loop_open": 1200} and s["drive"] == 0.0 and s["ok"] == 0.0, (s, be.faults())
    be = rc_run(backend, "target", 5.0, 1000, 500); s = be.signals()
    # target 5 V is set before tick 1000 and the node cannot pass 3.3 V: the error is above 0.2 V from tick 1000, the 200th run is tick 1199
    assert be.faults() == {"loop_open": 1199} and s["drive"] == 0.0 and s["ok"] == 0.0, (s, be.faults())
a, b = (rc_run(x, "wire_off", 1, 1000, 500).signals() for x in (JitBackend, PyBackend))
assert a == b

# (k) parser errors of the fault syntax
F1 = "signal x: f64 = 0\nfault f\n"
for bad, word in ((F1 + "every 10 ms task t:\n    when x > 0 for 15 ms:\n        x = 1\n", "multiple"),
                  (F1 + "every 10 ms task t:\n    when x > 0 for 0 ms:\n        x = 1\n", "greater than 0"),
                  (F1 + "every 10 ms task t:\n    when x > 0:\n        when x > 1 for 10 ms:\n            x = 1\n", "direct statement"),
                  (F1 + "every 10 ms task t:\n    repeat 2:\n        when x > 1 for 10 ms:\n            x = 1\n", "direct statement"),
                  (F1 + "every 10 ms task t:\n    raise g\n", "unknown fault"),
                  (F1 + "every 10 ms sim task t:\n    raise f\n", "sim task"),
                  ("input v: adc PA3 safe 0\n", "only for outputs"),
                  ("output d: pwm PA8 safe 1.5\n", "between 0 and 1"),
                  (F1 + "fault f\n", "already declared"),
                  (F1 + "signal f: f64 = 0\n", "already declared"),
                  ("signal x: f64 = 0\nfault x\n", "already declared")):
    try:
        parse(bad)
    except SyntaxError as e:
        assert word in str(e) and str(e).startswith("line "), e
    else:
        raise AssertionError("accepted: " + bad)
parse(DUR + "every 1 ms sim task t:\n    when x > 0 for 3 ms:\n        y = 1\n")      # a duration when is allowed in a sim task

print("all tests passed")
