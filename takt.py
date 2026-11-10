"""Takt: a prototype automotive language with a built-in cyclic kernel.

Run a script directly, no build step:   python takt.py demo.tk
Compare with plain interpretation:      python takt.py demo.tk --bench

How it gets its speed: the script is turned into LLVM machine code in memory when it is
loaded (a JIT, via llvmlite). There is no compiler to install and no file to build.
The same program can also run on a plain Python backend, used as the reference to check
that the machine code computes exactly the same values.

Language in one screen (see demo.tk):
    signal NAME: f64|i32|u8|u16|bool = VALUE     a global, fixed-size value
    every N ms task NAME:                        a task the kernel runs every N ms
        let X = EXPR                             task-local value
        NAME = EXPR                              write a signal or a local
        when EXPR: ... else: ...                 branch
        repeat N: ...                            loop with a FIXED count (always terminates)
    can 0xID every N ms: sig as u16 scale 0.25, sig as u8    pack signals into a CAN frame
There is no while loop, no recursion and no heap, so every task has a bounded run time.

Prototype limits: runs hosted on a desktop OS (simulated time, simulated CAN), not on a
microcontroller. All arithmetic is 64-bit float; integer signals convert on write.
"""
import ast, ctypes, re, sys, time

TYPES = {"f64": None, "i32": None, "u8": 0xFF, "u16": 0xFFFF, "bool": None}


# ------------------------------------------------------------------ parse
def parse(src):
    lines = []
    for no, raw in enumerate(src.splitlines(), 1):
        text = raw.split("#", 1)[0].rstrip()
        if text.strip():
            lines.append((len(text) - len(text.lstrip()), text.strip(), no))
    prog = {"signals": {}, "tasks": [], "can": []}

    def expr(text, no):
        try:
            return ast.parse(text, mode="eval").body
        except SyntaxError:
            raise SyntaxError(f"line {no}: cannot read expression '{text}'")

    def block(i, indent):
        body = []
        while i < len(lines) and lines[i][0] == indent:
            _, t, no = lines[i]
            deeper = lines[i + 1][0] if i + 1 < len(lines) and lines[i + 1][0] > indent else None
            if m := re.fullmatch(r"when (.+):", t):
                then, i = block(i + 1, deeper)
                other = []
                if i < len(lines) and lines[i][:2] == (indent, "else:"):
                    other, i = block(i + 1, lines[i + 1][0])
                body.append(("when", expr(m[1], no), then, other))
                continue
            if m := re.fullmatch(r"repeat (\d+):", t):
                inner, i = block(i + 1, deeper)
                body.append(("repeat", int(m[1]), inner))
                continue
            if m := re.fullmatch(r"let (\w+) = (.+)", t):
                body.append(("let", m[1], expr(m[2], no)))
            elif m := re.fullmatch(r"(\w+) = (.+)", t):
                body.append(("set", m[1], expr(m[2], no)))
            else:
                raise SyntaxError(f"line {no}: do not understand '{t}'")
            i += 1
        return body, i

    i = 0
    while i < len(lines):
        ind, t, no = lines[i]
        if ind:
            raise SyntaxError(f"line {no}: unexpected indentation")
        if m := re.fullmatch(r"signal (\w+): (\w+) = (.+)", t):
            if m[2] not in TYPES:
                raise SyntaxError(f"line {no}: unknown type '{m[2]}'")
            prog["signals"][m[1]] = (m[2], float(ast.literal_eval(m[3])))
            i += 1
        elif m := re.fullmatch(r"every (\d+) ms task (\w+):", t):
            body, i = block(i + 1, lines[i + 1][0])
            prog["tasks"].append((int(m[1]), m[2], body))
        elif m := re.fullmatch(r"can (0x[0-9A-Fa-f]+) every (\d+) ms: (.+)", t):
            fields, bits = [], 0
            for f in m[3].split(","):
                fm = re.fullmatch(r"\s*(\w+) as (u8|u16)(?: scale ([\d.]+))?\s*", f)
                if not fm:
                    raise SyntaxError(f"line {no}: bad CAN field '{f.strip()}'")
                fields.append((fm[1], 1 if fm[2] == "u8" else 2, float(fm[3] or 1)))
                bits += fields[-1][1]
            if bits > 8:
                raise SyntaxError(f"line {no}: CAN frame holds 8 bytes, this needs {bits}")
            prog["can"].append((int(m[1], 16), int(m[2]), fields))
            i += 1
        else:
            raise SyntaxError(f"line {no}: do not understand '{t}'")
    prog["tasks"].sort(key=lambda t: t[0])      # rate-monotonic: shortest period runs first
    return prog


def local_names(body, out=None):
    out = [] if out is None else out
    for s in body:
        if s[0] == "let" and s[1] not in out:
            out.append(s[1])
        elif s[0] == "when":
            local_names(s[2], out); local_names(s[3], out)
        elif s[0] == "repeat":
            local_names(s[2], out)
    return out


CMP = {ast.Lt: "<", ast.LtE: "<=", ast.Gt: ">", ast.GtE: ">=", ast.Eq: "==", ast.NotEq: "!="}
ARITH = {ast.Add: "+", ast.Sub: "-", ast.Mult: "*", ast.Div: "/"}


# ------------------------------------------------------------------ backend 1: reference (plain Python)
class PyBackend:
    name = "python"

    def __init__(self, prog):
        self.sig = list(prog["signals"])
        S = [v if prog["signals"][n][0] == "f64" else int(v) for n, (_, v) in prog["signals"].items()]
        out = ["def make(S, CAN, CNT, _sqrt, _clamp):"]
        for period, name, body in prog["tasks"]:
            out.append(f"    def task_{name}():")
            out += self.block(prog, body, set(local_names(body)), 2) or ["        pass"]
        for k, (_, period, fields) in enumerate(prog["can"]):
            out.append(f"    def can_{k}():")
            pos = 0
            for name, size, scale in fields:
                out.append(f"        r = int(S[{self.sig.index(name)}] / {scale!r}) & {(1 << 8 * size) - 1}")
                for j in range(size):
                    out.append(f"        CAN[{k}][{pos}] = (r >> {8 * j}) & 255")
                    pos += 1
            out.append(f"        CNT[{k}] += 1")
        out.append("    def run(t0, n):")
        out.append("        for tick in range(t0, t0 + n):")
        for period, name, _ in prog["tasks"]:
            out.append(f"            if tick % {period} == 0: task_{name}()")
        for k, (_, period, _) in enumerate(prog["can"]):
            out.append(f"            if tick % {period} == 0: can_{k}()")
        out += ["            pass", "    return run"]
        self.S, self.CAN, self.CNT = S, [[0] * 8 for _ in prog["can"]], [0] * len(prog["can"])
        env = {}
        exec("\n".join(out), env)
        import math
        self._run = env["make"](S, self.CAN, self.CNT, math.sqrt, lambda x, lo, hi: min(max(x, lo), hi))
        self.tick = 0

    def ex(self, n, loc):
        e = lambda x: self.ex(x, loc)
        if isinstance(n, ast.Constant):
            return repr(float(n.value))
        if isinstance(n, ast.Name):
            return f"L_{n.id}" if n.id in loc else f"S[{self.sig.index(n.id)}]"
        if isinstance(n, ast.BinOp) and type(n.op) in ARITH:
            return f"({e(n.left)} {ARITH[type(n.op)]} {e(n.right)})"
        if isinstance(n, ast.UnaryOp) and isinstance(n.op, ast.USub):
            return f"(-{e(n.operand)})"
        if isinstance(n, ast.UnaryOp) and isinstance(n.op, ast.Not):
            return f"({e(n.operand)} == 0)"
        if isinstance(n, ast.Compare) and len(n.ops) == 1:
            return f"({e(n.left)} {CMP[type(n.ops[0])]} {e(n.comparators[0])})"
        if isinstance(n, ast.BoolOp):
            op = " and " if isinstance(n.op, ast.And) else " or "
            return "(" + op.join(f"({e(v)} != 0)" for v in n.values) + ")"
        if isinstance(n, ast.Call) and n.func.id in ("min", "max", "abs", "sqrt", "clamp"):
            f = {"sqrt": "_sqrt", "clamp": "_clamp"}.get(n.func.id, n.func.id)
            return f"{f}({', '.join(e(a) for a in n.args)})"
        raise SyntaxError(f"unsupported expression: {ast.dump(n)[:60]}")

    def block(self, prog, body, loc, depth):
        pad, out = "    " * depth, []
        for s in body:
            if s[0] == "let":
                out.append(f"{pad}L_{s[1]} = {self.ex(s[2], loc)}")
            elif s[0] == "set":
                v = self.ex(s[2], loc)
                if s[1] in loc:
                    out.append(f"{pad}L_{s[1]} = {v}")
                else:
                    ty, i = prog["signals"][s[1]][0], self.sig.index(s[1])
                    v = {"f64": v, "i32": f"int({v})", "bool": f"(1 if {v} else 0)"}.get(ty, f"int({v}) & {TYPES[ty]}")
                    out.append(f"{pad}S[{i}] = {v}")
            elif s[0] == "when":
                out.append(f"{pad}if {self.ex(s[1], loc)}:")
                out += self.block(prog, s[2], loc, depth + 1) or [pad + "    pass"]
                if s[3]:
                    out.append(f"{pad}else:")
                    out += self.block(prog, s[3], loc, depth + 1)
            elif s[0] == "repeat":
                out.append(f"{pad}for _ in range({s[1]}):")
                out += self.block(prog, s[2], loc, depth + 1) or [pad + "    pass"]
        return out

    def run(self, n):
        self._run(self.tick, n); self.tick += n

    def signals(self):
        return {n: float(v) for n, v in zip(self.sig, self.S)}

    def frames(self):
        return [(self.CNT[k], bytes(self.CAN[k])) for k in range(len(self.CNT))]


# ------------------------------------------------------------------ backend 2: machine code (LLVM JIT)
class JitBackend:
    name = "machine code (JIT)"

    def __init__(self, prog):
        import llvmlite.ir as ir, llvmlite.binding as llvm
        llvm.initialize_native_target(); llvm.initialize_native_asmprinter()
        self.ir, D, I64, I8 = ir, ir.DoubleType(), ir.IntType(64), ir.IntType(8)
        self.D, self.I64, self.prog = D, I64, prog
        mod = ir.Module("takt"); mod.triple = llvm.get_process_triple()
        self.mod, self.g = mod, {}
        for name, (ty, init) in prog["signals"].items():
            g = ir.GlobalVariable(mod, D if ty == "f64" else I64, "S_" + name)
            g.initializer = ir.Constant(g.value_type, init if ty == "f64" else int(init))
            self.g[name] = g
        tick = ir.GlobalVariable(mod, I64, "tick"); tick.initializer = ir.Constant(I64, 0)
        void = ir.FunctionType(ir.VoidType(), [])
        calls = []
        for period, name, body in prog["tasks"]:
            fn = ir.Function(mod, void, "task_" + name)
            b = ir.IRBuilder(fn.append_basic_block("entry"))
            loc = {n: b.alloca(D, name=n) for n in local_names(body)}
            self.block(b, body, loc)
            b.ret_void(); calls.append((period, fn))
        for k, (_, period, fields) in enumerate(prog["can"]):
            buf = ir.GlobalVariable(mod, ir.ArrayType(I8, 8), f"CAN_{k}"); buf.initializer = ir.Constant(buf.value_type, [0] * 8)
            cnt = ir.GlobalVariable(mod, I64, f"CNT_{k}"); cnt.initializer = ir.Constant(I64, 0)
            fn = ir.Function(mod, void, f"can_{k}")
            b = ir.IRBuilder(fn.append_basic_block("entry")); pos = 0
            for name, size, scale in fields:
                raw = b.and_(b.fptosi(b.fdiv(self.load(b, name), ir.Constant(D, scale)), I64), ir.Constant(I64, (1 << 8 * size) - 1))
                for j in range(size):
                    byte = b.trunc(b.lshr(raw, ir.Constant(I64, 8 * j)), I8)
                    b.store(byte, b.gep(buf, [ir.Constant(ir.IntType(32), 0), ir.Constant(ir.IntType(32), pos)])); pos += 1
            b.store(b.add(b.load(cnt), ir.Constant(I64, 1)), cnt)
            b.ret_void(); calls.append((period, fn))
        # the kernel: one tick = 1 ms; every task whose period divides the tick runs, shortest period first
        run = ir.Function(mod, ir.FunctionType(ir.VoidType(), [I64]), "tk_run")
        b = ir.IRBuilder(run.append_basic_block("entry"))
        i = b.alloca(I64); b.store(ir.Constant(I64, 0), i)
        head, body_bb, done = (run.append_basic_block(n) for n in ("head", "body", "done"))
        b.branch(head); b.position_at_end(head)
        b.cbranch(b.icmp_signed("<", b.load(i), run.args[0]), body_bb, done)
        b.position_at_end(body_bb)
        t = b.load(tick)
        for period, fn in calls:
            with b.if_then(b.icmp_signed("==", b.srem(t, ir.Constant(I64, period)), ir.Constant(I64, 0))):
                b.call(fn, [])
        b.store(b.add(t, ir.Constant(I64, 1)), tick)
        b.store(b.add(b.load(i), ir.Constant(I64, 1)), i)
        b.branch(head); b.position_at_end(done); b.ret_void()

        m = llvm.parse_assembly(str(mod)); m.verify()
        tm = llvm.Target.from_default_triple().create_target_machine(opt=3)
        pb = llvm.create_pass_builder(tm, llvm.create_pipeline_tuning_options(speed_level=3))
        pb.getModulePassManager().run(m, pb)
        self.ee = llvm.create_mcjit_compiler(m, tm); self.ee.finalize_object()
        self._run = ctypes.CFUNCTYPE(None, ctypes.c_int64)(self.ee.get_function_address("tk_run"))

    def load(self, b, name):
        v = b.load(self.g[name])
        return v if self.prog["signals"][name][0] == "f64" else b.sitofp(v, self.D)

    def ex(self, b, n, loc):
        ir, D = self.ir, self.D
        e = lambda x: self.ex(b, x, loc)
        truth = lambda v: b.fcmp_ordered("!=", v, ir.Constant(D, 0.0))
        if isinstance(n, ast.Constant):
            return ir.Constant(D, float(n.value))
        if isinstance(n, ast.Name):
            if n.id in loc:
                return b.load(loc[n.id])
            if n.id not in self.g:
                raise SyntaxError(f"unknown name '{n.id}'")
            return self.load(b, n.id)
        if isinstance(n, ast.BinOp) and type(n.op) in ARITH:
            return {"+": b.fadd, "-": b.fsub, "*": b.fmul, "/": b.fdiv}[ARITH[type(n.op)]](e(n.left), e(n.right))
        if isinstance(n, ast.UnaryOp) and isinstance(n.op, ast.USub):
            return b.fsub(ir.Constant(D, -0.0), e(n.operand))
        if isinstance(n, ast.UnaryOp) and isinstance(n.op, ast.Not):
            return b.uitofp(b.fcmp_ordered("==", e(n.operand), ir.Constant(D, 0.0)), D)
        if isinstance(n, ast.Compare) and len(n.ops) == 1:
            return b.uitofp(b.fcmp_ordered(CMP[type(n.ops[0])], e(n.left), e(n.comparators[0])), D)
        if isinstance(n, ast.BoolOp):
            acc = truth(e(n.values[0]))
            for v in n.values[1:]:
                acc = (b.and_ if isinstance(n.op, ast.And) else b.or_)(acc, truth(e(v)))
            return b.uitofp(acc, D)
        if isinstance(n, ast.Call) and n.func.id in ("min", "max", "abs", "sqrt", "clamp"):
            a = [e(x) for x in n.args]
            lo = lambda x, y: b.select(b.fcmp_ordered("<", y, x), y, x)     # same tie rule as Python's min
            hi = lambda x, y: b.select(b.fcmp_ordered(">", y, x), y, x)
            if n.func.id == "min":
                r = a[0]
                for x in a[1:]: r = lo(r, x)
                return r
            if n.func.id == "max":
                r = a[0]
                for x in a[1:]: r = hi(r, x)
                return r
            if n.func.id == "clamp":
                return lo(hi(a[0], a[1]), a[2])
            return b.call(self.mod.declare_intrinsic("llvm.fabs" if n.func.id == "abs" else "llvm.sqrt", [D]), a)
        raise SyntaxError(f"unsupported expression: {ast.dump(n)[:60]}")

    def block(self, b, body, loc):
        ir, D, I64 = self.ir, self.D, self.I64
        for s in body:
            if s[0] == "let" or (s[0] == "set" and s[1] in loc):
                b.store(self.ex(b, s[2], loc), loc[s[1]])
            elif s[0] == "set":
                if s[1] not in self.g:
                    raise SyntaxError(f"unknown signal '{s[1]}'")
                v, ty = self.ex(b, s[2], loc), self.prog["signals"][s[1]][0]
                if ty == "bool":
                    v = b.zext(b.fcmp_ordered("!=", v, ir.Constant(D, 0.0)), I64)
                elif ty != "f64":
                    v = b.fptosi(v, I64)
                    if TYPES[ty]:
                        v = b.and_(v, ir.Constant(I64, TYPES[ty]))
                b.store(v, self.g[s[1]])
            elif s[0] == "when":
                cond = b.fcmp_ordered("!=", self.ex(b, s[1], loc), ir.Constant(D, 0.0))
                with b.if_else(cond) as (then, other):
                    with then: self.block(b, s[2], loc)
                    with other: self.block(b, s[3], loc)
            elif s[0] == "repeat":
                with b.goto_entry_block():
                    c = b.alloca(I64)
                b.store(ir.Constant(I64, 0), c)
                fn = b.function
                head, inner, done = (fn.append_basic_block(n) for n in ("rh", "rb", "rd"))
                b.branch(head); b.position_at_end(head)
                b.cbranch(b.icmp_signed("<", b.load(c), ir.Constant(I64, s[1])), inner, done)
                b.position_at_end(inner)
                self.block(b, s[2], loc)
                b.store(b.add(b.load(c), ir.Constant(I64, 1)), c)
                b.branch(head); b.position_at_end(done)

    def run(self, n):
        self._run(n)

    def _read(self, name, ctype):
        return ctype.from_address(self.ee.get_global_value_address(name)).value

    def signals(self):
        return {n: float(self._read("S_" + n, ctypes.c_double if ty == "f64" else ctypes.c_int64))
                for n, (ty, _) in self.prog["signals"].items()}

    def frames(self):
        return [(self._read(f"CNT_{k}", ctypes.c_int64),
                 bytes((ctypes.c_ubyte * 8).from_address(self.ee.get_global_value_address(f"CAN_{k}"))))
                for k in range(len(self.prog["can"]))]


# ------------------------------------------------------------------ command line
def timed(backend, prog, ms):
    t0 = time.perf_counter(); be = backend(prog); t1 = time.perf_counter()
    be.run(ms); t2 = time.perf_counter()
    return be, t1 - t0, t2 - t1


def report(be, prog, ms, load_s, run_s):
    print(f"\n[{be.name}]  loaded in {load_s * 1000:.1f} ms, ran {ms / 1000:g} s of vehicle time in {run_s * 1000:.2f} ms")
    print(f"  {run_s / ms * 1e9:.0f} ns per 1 ms tick = {run_s / ms * 100000:.4f} % of the time budget")
    for n, v in be.signals().items():
        print(f"  {n:10s} = {v:.6g}")
    for (cid, period, _), (count, data) in zip(prog["can"], be.frames()):
        print(f"  CAN 0x{cid:03X} every {period} ms: {count} frames, last = {data.hex(' ').upper()}")


def main(argv):
    if len(argv) < 2:
        sys.exit(__doc__)
    ms = int(argv[argv.index("--ms") + 1]) if "--ms" in argv else 60_000
    prog = parse(open(argv[1], encoding="utf-8").read())
    if "--bench" in argv:
        jit, jl, jr = timed(JitBackend, prog, ms)
        py, pl, pr = timed(PyBackend, prog, ms)
        report(jit, prog, ms, jl, jr); report(py, prog, ms, pl, pr)
        a, b = jit.signals(), py.signals()
        worst = max(abs(a[k] - b[k]) / max(1.0, abs(b[k])) for k in a)
        same = worst < 1e-9 and jit.frames() == py.frames()
        print(f"\nSame results on both backends: {'YES' if same else 'NO'} (largest relative difference {worst:.2e})")
        print(f"Speed-up of machine code over plain Python: {pr / jr:.0f}x")
        sys.exit(0 if same else 1)
    be, load_s, run_s = timed(PyBackend if "--py" in argv else JitBackend, prog, ms)
    report(be, prog, ms, load_s, run_s)


if __name__ == "__main__":
    main(sys.argv)
