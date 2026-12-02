"""Tempo: a prototype automotive language with a built-in cyclic kernel.

Run a script directly, no build step:   python tempo.py demo.tempo
Compare with plain interpretation, C++:  python tempo.py demo.tempo --bench
Per-entry timing / soft real time:       python tempo.py demo.tempo --stats | --rt [SECONDS]
Native object file (ahead of time):      python tempo.py demo.tempo --emit build/demo.o
STM32 object (Cortex-M4, soft float):    python tempo.py demo.tempo --emit build/m4.o --target cortex-m4

How it gets its speed: the script is turned into LLVM machine code in memory when it is
loaded (a JIT, via llvmlite). There is no compiler to install and no file to build.
The same program can also run on a plain Python backend, used as the reference to check
that the machine code computes exactly the same values.

Language in one screen (see demo.tempo):
    signal NAME: f64|i32|u8|u16|bool = VALUE     a global, fixed-size value
    every N ms [offset M ms] [budget U us] task NAME:   a task, runs when tick % N == M (M < N)
        let X = EXPR                             task-local value
        NAME = EXPR                              write a signal or a local
        when EXPR: ... else: ...                 branch
        repeat N: ...                            loop with a FIXED count (always terminates)
    can 0xID every N ms [offset M ms]: sig as u16 scale 0.25, sig as u8    pack signals into a CAN frame
    input NAME: adc PA1..PA7                     read-only f64 signal, volts 0..3.3 (STM32 ADC1; a plain signal on the host)
    output NAME: pwm PA8..PA11 [safe V]          f64 signal, duty 0..1, applied to TIM1 after the tasks (plain signal on the host);
                                                 while any fault is active the kernel forces it to V (0..1, default 0)
    fault NAME                                   a latched fault; raise NAME (in a normal task) activates it and stores the tick
    when EXPR for N ms: ... else: ...            direct statement of a task: true for N ms in a row (N a multiple of the period)
    every N ms [offset M ms] sim task NAME:      host-only task (models the outside world, may write inputs); not in the cortex-m4 object
There is no while loop, no recursion and no heap, so every task has a bounded run time.

Prototype limits: on a desktop OS time and CAN are simulated. On a microcontroller it has
run on one board family only (STM32F405/F407, see stm32/ and the README); CAN frames stay in
memory there. All arithmetic is 64-bit float; integer signals convert on write.
"""
import ast, ctypes, os, re, shutil, subprocess, sys, time

TYPES = {"f64": None, "i32": None, "u8": 0xFF, "u16": 0xFFFF, "bool": None}


# ------------------------------------------------------------------ parse
def parse(src):
    lines = []
    for no, raw in enumerate(src.splitlines(), 1):
        text = raw.split("#", 1)[0].rstrip()
        if text.strip():
            lines.append((len(text) - len(text.lstrip()), text.strip(), no))
    prog = {"signals": {}, "tasks": [], "can": [], "inputs": {}, "outputs": {}, "sim": set(),
            "faults": [], "safe": {}, "nwhen": 0}
    sim, normal_writes, raises = False, [], []              # normal_writes: (signal, line) set by non-sim tasks, checked against inputs at the end; raises: (fault, line)

    def expr(text, no):
        try:
            return ast.parse(text, mode="eval").body
        except SyntaxError:
            raise SyntaxError(f"line {no}: cannot read expression '{text}'")

    def timing(period, offset, budget, no):     # -> (period ms, offset ms, budget us); budget defaults to the period
        period, offset = int(period), int(offset or 0)
        if offset >= period:
            raise SyntaxError(f"line {no}: offset {offset} ms must be smaller than the period {period} ms")
        return period, offset, float(budget) if budget else period * 1000.0

    def block(i, indent, period=None):          # period is set only for the top level of a task body
        body = []
        while i < len(lines) and lines[i][0] == indent:
            _, t, no = lines[i]
            deeper = lines[i + 1][0] if i + 1 < len(lines) and lines[i + 1][0] > indent else None
            if m := re.fullmatch(r"when (.+) for (\d+) ms:", t):
                if period is None:
                    raise SyntaxError(f"line {no}: 'when ... for N ms' must be a direct statement of a task, not nested in when, else or repeat")
                n = int(m[2])
                if n <= 0 or n % period:
                    raise SyntaxError(f"line {no}: {n} ms must be greater than 0 and a multiple of the task period {period} ms")
                k = prog["nwhen"]; prog["nwhen"] += 1
                then, i = block(i + 1, deeper)
                other = []
                if i < len(lines) and lines[i][:2] == (indent, "else:"):
                    other, i = block(i + 1, lines[i + 1][0])
                body.append(("dwhen", expr(m[1], no), n // period, k, then, other))
                continue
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
            if m := re.fullmatch(r"raise (\w+)", t):
                if sim:
                    raise SyntaxError(f"line {no}: 'raise' is not allowed in a sim task (it does not exist on the chip)")
                raises.append((m[1], no))
                body.append(("raise", m[1]))
            elif m := re.fullmatch(r"let (\w+) = (.+)", t):
                body.append(("let", m[1], expr(m[2], no)))
            elif m := re.fullmatch(r"(\w+) = (.+)", t):
                if not sim:
                    normal_writes.append((m[1], no))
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
        if m := re.fullmatch(r"fault (\w+)", t):
            if m[1] in prog["signals"] or m[1] in prog["faults"]:
                raise SyntaxError(f"line {no}: '{m[1]}' is already declared")
            prog["faults"].append(m[1])
            i += 1
        elif m := re.fullmatch(r"signal (\w+): (\w+) = (.+)", t):
            if m[1] in prog["faults"]:
                raise SyntaxError(f"line {no}: '{m[1]}' is already declared")
            if m[2] not in TYPES:
                raise SyntaxError(f"line {no}: unknown type '{m[2]}'")
            prog["signals"][m[1]] = (m[2], float(ast.literal_eval(m[3])))
            i += 1
        elif m := re.fullmatch(r"(input|output) (\w+): (\w+) (\w+)(?: safe (\S+))?", t):
            kind, name, mode, pin, safe = m.groups()
            if safe and kind == "input":
                raise SyntaxError(f"line {no}: 'safe' is only for outputs")
            try:
                safe = float(safe or 0)
            except ValueError:
                raise SyntaxError(f"line {no}: bad safe value")
            if not 0 <= safe <= 1:
                raise SyntaxError(f"line {no}: safe value {safe:g} must be between 0 and 1")
            if mode != ("adc" if kind == "input" else "pwm"):
                raise SyntaxError(f"line {no}: an {kind} is '{'adc PA1..PA7' if kind == 'input' else 'pwm PA8..PA11'}', not '{mode}'")
            n = int(pin[2:]) if re.fullmatch(r"PA\d+", pin) else -1
            if pin == "PA0":
                raise SyntaxError(f"line {no}: PA0 is the board's button; adc pins are PA1..PA7")
            if n not in (range(1, 8) if kind == "input" else range(8, 12)):
                raise SyntaxError(f"line {no}: {mode} supports {'PA1..PA7' if kind == 'input' else 'PA8..PA11'}, not '{pin}'")
            if name in prog["signals"] or name in prog["faults"]:
                raise SyntaxError(f"line {no}: '{name}' is already declared")
            prog["signals"][name] = ("f64", 0.0)
            prog[kind + "s"][name] = n
            if kind == "output":
                prog["safe"][name] = safe
            i += 1
        elif m := re.fullmatch(r"every (\d+) ms(?: offset (\d+) ms)?(?: budget (\d+(?:\.\d*)?|\.\d+) us)?( sim)? task (\w+):", t):
            sched = timing(m[1], m[2], m[3], no)
            sim = bool(m[4])
            body, i = block(i + 1, lines[i + 1][0], sched[0])
            prog["tasks"].append((*sched, m[5], body))
            if sim:
                prog["sim"].add(m[5])
            sim = False
        elif m := re.fullmatch(r"can (0x[0-9A-Fa-f]+) every (\d+) ms(?: offset (\d+) ms)?: (.+)", t):
            sched = timing(m[2], m[3], None, no)
            fields, bits = [], 0
            for f in m[4].split(","):
                fm = re.fullmatch(r"\s*(\w+) as (u8|u16)(?: scale ([\d.]+))?\s*", f)
                if not fm:
                    raise SyntaxError(f"line {no}: bad CAN field '{f.strip()}'")
                fields.append((fm[1], 1 if fm[2] == "u8" else 2, float(fm[3] or 1)))
                bits += fields[-1][1]
            if bits > 8:
                raise SyntaxError(f"line {no}: CAN frame holds 8 bytes, this needs {bits}")
            prog["can"].append((int(m[1], 16), *sched, fields))
            i += 1
        else:
            raise SyntaxError(f"line {no}: do not understand '{t}'")
    for name, no in normal_writes:
        if name in prog["inputs"]:
            raise SyntaxError(f"line {no}: input '{name}' is read-only in a normal task (only a sim task may write it)")
    for name, no in raises:
        if name not in prog["faults"]:
            raise SyntaxError(f"line {no}: unknown fault '{name}'")
    prog["tasks"].sort(key=lambda t: t[0])      # rate-monotonic: shortest period runs first
    return prog


def local_names(body, out=None):
    out = [] if out is None else out
    for s in body:
        if s[0] == "let" and s[1] not in out:
            out.append(s[1])
        elif s[0] == "when":
            local_names(s[2], out); local_names(s[3], out)
        elif s[0] == "dwhen":
            local_names(s[4], out); local_names(s[5], out)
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
        self.prog = prog
        out = ["def make(S, CAN, CNT, F, W, _sqrt, _clamp):"]
        for *_, name, body in prog["tasks"]:
            out.append(f"    def task_{name}(tick):")
            out += self.block(prog, body, set(local_names(body)), 2) or ["        pass"]
        for k, (*_, fields) in enumerate(prog["can"]):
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
        for sim in (False, True):                   # order: normal tasks, fault override, CAN frames, sim tasks
            for period, off, _, name, _ in prog["tasks"]:
                if (name in prog["sim"]) == sim:
                    out.append(f"            if tick % {period} == {off}: task_{name}(tick)")
            if not sim:
                if prog["faults"]:                  # safe state: only scripts that declare faults get this
                    out.append("            if max(F) >= 0:")
                    out += [f"                S[{self.sig.index(n)}] = {v!r}" for n, v in prog["safe"].items()] or ["                pass"]
                for k, (_, period, off, _, _) in enumerate(prog["can"]):
                    out.append(f"            if tick % {period} == {off}: can_{k}()")
        out += ["            pass", "    return run"]
        self.S, self.CAN, self.CNT = S, [[0] * 8 for _ in prog["can"]], [0] * len(prog["can"])
        self.F = [-1] * len(prog["faults"])
        env = {}
        exec("\n".join(out), env)
        import math
        self._run = env["make"](S, self.CAN, self.CNT, self.F, [0] * prog["nwhen"], math.sqrt, lambda x, lo, hi: min(max(x, lo), hi))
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
            elif s[0] == "raise":
                i = prog["faults"].index(s[1])
                out.append(f"{pad}if F[{i}] < 0: F[{i}] = tick")
            elif s[0] == "dwhen":
                _, cnd, need, k, then, other = s
                out.append(f"{pad}W[{k}] = min(W[{k}] + 1, {need}) if {self.ex(cnd, loc)} else 0")
                out.append(f"{pad}if W[{k}] >= {need}:")
                out += self.block(prog, then, loc, depth + 1) or [pad + "    pass"]
                if other:
                    out.append(f"{pad}else:")
                    out += self.block(prog, other, loc, depth + 1)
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

    def faults(self):
        return {n: v if v >= 0 else None for n, v in zip(self.prog["faults"], self.F)}

    def set(self, name, value):                     # write a signal from outside; unknown name: KeyError
        self.S[self.sig.index(name)] = float(value) if self.prog["signals"][name][0] == "f64" else int(value)

    def frames(self):
        return [(self.CNT[k], bytes(self.CAN[k])) for k in range(len(self.CNT))]


# ------------------------------------------------------------------ backend 2: machine code (LLVM JIT)
class JitBackend:
    name = "machine code (JIT)"

    def __init__(self, prog, obj=None, target=None):
        import llvmlite.ir as ir, llvmlite.binding as llvm
        llvm.initialize_native_target(); llvm.initialize_native_asmprinter()
        arm = target == "cortex-m4"                 # object only: no JIT, no cycle-counter kernel, soft-float doubles
        if target and not arm:
            raise SystemExit(f"unknown --target '{target}' (only cortex-m4)")
        if arm:
            llvm.initialize_all_targets(); llvm.initialize_all_asmprinters()
            tm = llvm.Target.from_triple("thumbv7em-none-eabi").create_target_machine(cpu="cortex-m4", features="+soft-float", opt=3, abiname="aapcs")
        self.ir, D, I64, I8 = ir, ir.DoubleType(), ir.IntType(64), ir.IntType(8)
        self.D, self.I64, self.prog = D, I64, prog
        mod = ir.Module("tempo"); mod.triple = "thumbv7em-none-eabi" if arm else llvm.get_process_triple()
        if arm:
            mod.data_layout = str(tm.target_data)
        self.mod, self.g = mod, {}
        for name, (ty, init) in prog["signals"].items():
            g = ir.GlobalVariable(mod, D if ty == "f64" else I64, "S_" + name)
            g.initializer = ir.Constant(g.value_type, init if ty == "f64" else int(init))
            self.g[name] = g
        tick = ir.GlobalVariable(mod, I64, "tick"); tick.initializer = ir.Constant(I64, 0)
        self.tg, self.wc, self.F = tick, {}, {}
        for n in prog["faults"]:                    # tick of first occurrence, -1 = not active
            self.F[n] = ir.GlobalVariable(mod, I64, "F_" + n); self.F[n].initializer = ir.Constant(I64, -1)
        if prog["faults"]:
            self.fany = ir.GlobalVariable(mod, I64, "fault_any"); self.fany.initializer = ir.Constant(I64, 0)
        void = ir.FunctionType(ir.VoidType(), [])
        calls = []                                  # schedule entries: (label, period, offset, budget us, function)

        def task(t):
            period, off, bud, name, body = t
            fn = ir.Function(mod, void, "task_" + name)
            fn.linkage = "internal"
            b = ir.IRBuilder(fn.append_basic_block("entry"))
            loc = {n: b.alloca(D, name=n) for n in local_names(body)}
            self.block(b, body, loc)
            b.ret_void(); calls.append((name, period, off, bud, fn))
        for t in prog["tasks"]:
            if t[3] not in prog["sim"]:
                task(t)
        nn = len(calls)                             # tasks come first; the fault override follows them
        for k, (cid, period, off, bud, fields) in enumerate(prog["can"]):
            buf = ir.GlobalVariable(mod, ir.ArrayType(I8, 8), f"CAN_{k}"); buf.initializer = ir.Constant(buf.value_type, [0] * 8)
            cnt = ir.GlobalVariable(mod, I64, f"CNT_{k}"); cnt.initializer = ir.Constant(I64, 0)
            fn = ir.Function(mod, void, f"can_{k}")
            fn.linkage = "internal"
            b = ir.IRBuilder(fn.append_basic_block("entry")); pos = 0
            for name, size, scale in fields:
                raw = b.and_(b.fptosi(b.fdiv(self.load(b, name), ir.Constant(D, scale)), I64), ir.Constant(I64, (1 << 8 * size) - 1))
                for j in range(size):
                    byte = b.trunc(b.lshr(raw, ir.Constant(I64, 8 * j)), I8)
                    b.store(byte, b.gep(buf, [ir.Constant(ir.IntType(32), 0), ir.Constant(ir.IntType(32), pos)])); pos += 1
            b.store(b.add(b.load(cnt), ir.Constant(I64, 1)), cnt)
            b.ret_void(); calls.append((f"can 0x{cid:03X}", period, off, bud, fn))
        for t in prog["tasks"]:
            if t[3] in prog["sim"] and not arm:     # sim tasks exist on the host only
                task(t)
        self.entries = [c[:4] for c in calls]
        # the kernel: one tick = 1 ms. Each entry has a countdown, loaded with its offset; at 0 it runs and reloads the
        # period, then every counter counts down. No division. Order: tasks by period, fault override, CAN frames, sim tasks.
        G = lambda name, v=0: setattr(g := ir.GlobalVariable(mod, I64, name), "initializer", ir.Constant(I64, v)) or g
        C = lambda v: ir.Constant(I64, v)
        ctr = [G(f"CTR_{k}", c[2]) for k, c in enumerate(calls)]
        if not arm:
            rd = ir.Function(mod, ir.FunctionType(I64, []), "llvm.readcyclecounter")
            cyc = ir.Function(mod, ir.FunctionType(I64, []), "tempo_cycles")
            b = ir.IRBuilder(cyc.append_basic_block("entry")); b.ret(b.call(rd, []))
            prof = {n: [G(f"{n}_{k}") for k in range(len(calls))] for n in ("ACT", "CYC", "MAX", "MISS", "BUD")}

        def tick_fn(name, profiled):                # tempo_tick: exactly one tick (what a timer interrupt would call)
            fn = ir.Function(mod, void, name); fn.attributes.add("alwaysinline")
            b = ir.IRBuilder(fn.append_basic_block("entry"))
            def entry(k):
                _, period, _, _, call = calls[k]
                with b.if_then(b.icmp_signed("==", b.load(ctr[k]), C(0))):
                    if profiled:
                        t0 = b.call(rd, []); b.call(call, []); d = b.sub(b.call(rd, []), t0)
                        for n, v in (("ACT", C(1)), ("CYC", d)):
                            b.store(b.add(b.load(prof[n][k]), v), prof[n][k])
                        mx = b.load(prof["MAX"][k])
                        b.store(b.select(b.icmp_signed(">", d, mx), d, mx), prof["MAX"][k])
                        b.store(b.add(b.load(prof["MISS"][k]), b.zext(b.icmp_signed(">", d, b.load(prof["BUD"][k])), I64)), prof["MISS"][k])
                    else:
                        b.call(call, [])
                    b.store(C(period), ctr[k])
                b.store(b.sub(b.load(ctr[k]), C(1)), ctr[k])
            for k in range(nn):
                entry(k)
            if prog["faults"]:                      # safe state: while any fault is active every output gets its safe value
                with b.if_then(b.icmp_signed("!=", b.load(self.fany), C(0))):
                    for n, v in prog["safe"].items():
                        b.store(ir.Constant(D, v), self.g[n])
            for k in range(nn, len(calls)):
                entry(k)
            b.store(b.add(b.load(tick), C(1)), tick)
            b.ret_void()
            return fn

        def loop_fn(name, step):                    # tempo_run(n): n ticks
            run = ir.Function(mod, ir.FunctionType(ir.VoidType(), [I64]), name)
            b = ir.IRBuilder(run.append_basic_block("entry"))
            i = b.alloca(I64); b.store(C(0), i)
            head, body_bb, done = (run.append_basic_block(n) for n in ("head", "body", "done"))
            b.branch(head); b.position_at_end(head)
            b.cbranch(b.icmp_signed("<", b.load(i), run.args[0]), body_bb, done)
            b.position_at_end(body_bb); b.call(step, [])
            b.store(b.add(b.load(i), C(1)), i)
            b.branch(head); b.position_at_end(done); b.ret_void()

        loop_fn("tempo_run", tick_fn("tempo_tick", False))
        if not arm:
            loop_fn("tempo_run_prof", tick_fn("tempo_tick_prof", True))

        m = llvm.parse_assembly(str(mod)); m.verify()
        if not arm:
            tm = llvm.Target.from_default_triple().create_target_machine(opt=3)
        pb = llvm.create_pass_builder(tm, llvm.create_pipeline_tuning_options(speed_level=3))
        pb.getModulePassManager().run(m, pb)
        if obj:                                     # ahead-of-time path: native object file, no JIT needed
            os.makedirs(os.path.dirname(os.path.abspath(obj)), exist_ok=True)
            open(obj, "wb").write(tm.emit_object(m))
            self.exported = [f.name for f in m.functions if not f.is_declaration and f.linkage == llvm.Linkage.external]
            if arm:
                return
        self.ee = llvm.create_mcjit_compiler(m, tm); self.ee.finalize_object()
        addr = self.ee.get_function_address
        self._run = ctypes.CFUNCTYPE(None, ctypes.c_int64)(addr("tempo_run"))
        self._runp = ctypes.CFUNCTYPE(None, ctypes.c_int64)(addr("tempo_run_prof"))
        self._tick = ctypes.CFUNCTYPE(None)(addr("tempo_tick"))
        self._cycles = ctypes.CFUNCTYPE(ctypes.c_int64)(addr("tempo_cycles"))
        self.hz = 0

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
            elif s[0] == "raise":
                with b.if_then(b.icmp_signed("<", b.load(self.F[s[1]]), ir.Constant(I64, 0))):
                    b.store(b.load(self.tg), self.F[s[1]]); b.store(ir.Constant(I64, 1), self.fany)
            elif s[0] == "dwhen":
                _, cnd, need, k, then, other = s
                if k not in self.wc:
                    g = self.wc[k] = ir.GlobalVariable(self.mod, I64, f"WC_{k}"); g.linkage = "internal"; g.initializer = ir.Constant(I64, 0)
                N = ir.Constant(I64, need)
                nx = b.add(b.load(self.wc[k]), ir.Constant(I64, 1))
                nx = b.select(b.icmp_signed("<", nx, N), nx, N)
                nx = b.select(b.fcmp_ordered("!=", self.ex(b, cnd, loc), ir.Constant(D, 0.0)), nx, ir.Constant(I64, 0))
                b.store(nx, self.wc[k])
                with b.if_else(b.icmp_signed(">=", nx, N)) as (yes, no):
                    with yes: self.block(b, then, loc)
                    with no: self.block(b, other, loc)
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

    def tick(self):
        self._tick()

    def run_prof(self, n):
        if not self.hz:                             # calibrate the cycle counter against wall clock (~50 ms), set budgets
            c0, t0 = self._cycles(), time.perf_counter()
            while time.perf_counter() - t0 < 0.05: pass
            self.hz = (self._cycles() - c0) / (time.perf_counter() - t0)
            for k, (_, _, _, bud) in enumerate(self.entries):
                self._write(f"BUD_{k}", int(bud * 1e-6 * self.hz))
        self._runp(n)

    def stats(self):                                # per entry: label, period, activations, avg ns, max ns, max % of budget, misses
        rows = []
        for k, (label, period, _, bud) in enumerate(self.entries):
            act, cyc, mx, miss = (self._read(f"{n}_{k}", ctypes.c_int64) for n in ("ACT", "CYC", "MAX", "MISS"))
            ns = 1e9 / self.hz
            rows.append((label, period, act, cyc / act * ns if act else 0.0, mx * ns, mx * ns / (bud * 1000) * 100 if bud else float("inf"), miss))
        return rows

    def _write(self, name, v, ctype=ctypes.c_int64):
        ctype.from_address(self.ee.get_global_value_address(name)).value = v

    def set(self, name, value):                     # write a signal from outside; unknown name: KeyError
        f64 = self.prog["signals"][name][0] == "f64"
        self._write("S_" + name, float(value) if f64 else int(value), ctypes.c_double if f64 else ctypes.c_int64)

    def faults(self):
        return {n: v if (v := self._read("F_" + n, ctypes.c_int64)) >= 0 else None for n in self.prog["faults"]}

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
    for (cid, period, *_), (count, data) in zip(prog["can"], be.frames()):
        print(f"  CAN 0x{cid:03X} every {period} ms: {count} frames, last = {data.hex(' ').upper()}")
    for n, v in be.faults().items():
        print(f"  fault {n}: not active" if v is None else f"  FAULT {n}: active since tick {v}")


REPS = 7


def best_ns(run, n):                                # best of REPS runs of n ticks, ns per tick
    ts = []
    for _ in range(REPS):
        t = time.perf_counter(); run(n); ts.append(time.perf_counter() - t)
    return min(ts) / n * 1e9


def find_cxx():                                     # MSYS2 first, then PATH. (Visual Studio cl needs vcvars: not used.)
    for d in ("ucrt64", "mingw64", "clang64"):
        for exe in ("g++.exe", "clang++.exe"):
            if os.path.exists(p := rf"C:\msys64\{d}\bin\{exe}"):
                return p
    return shutil.which("g++") or shutil.which("clang++")


def run_cpp(script, ms, tms):                       # compile <script stem>.cpp with -O2, run it; None if skipped
    src = os.path.splitext(script)[0] + ".cpp"
    if not os.path.exists(src):
        return None
    cxx = find_cxx()
    if not cxx:
        print("\nNo C++ compiler found (looked in C:\\msys64 and on PATH): C++ comparison skipped.")
        return None
    out = os.path.join(os.path.dirname(os.path.abspath(script)), "build", os.path.splitext(os.path.basename(src))[0] + (".exe" if os.name == "nt" else ""))
    os.makedirs(os.path.dirname(out), exist_ok=True)
    env = {**os.environ, "PATH": os.path.dirname(cxx) + os.pathsep + os.environ["PATH"]}    # so its DLLs resolve
    cmd = [cxx, "-O2", "-ffp-contract=off", "-o", out, src]
    try:
        subprocess.run(cmd, env=env, check=True, capture_output=True, text=True)
        txt = subprocess.run([out, str(ms), str(tms)], env=env, check=True, capture_output=True, text=True).stdout
    except (subprocess.CalledProcessError, OSError) as e:
        print(f"\nC++ comparison skipped, {cxx} failed: {(getattr(e, 'stderr', '') or str(e)).strip()[:300]}")
        return None
    r = {"cmd": " ".join(os.path.basename(c) if c == cxx else c for c in cmd), "sig": {}, "can": []}
    for line in txt.splitlines():
        w = line.split()
        if w[0] == "S": r["sig"][w[1]] = float(w[2])
        elif w[0] == "CAN": r["can"].append((int(w[1]), bytes.fromhex(w[2])))
        elif w[0] == "NS": r["ns"] = float(w[1])
    return r


def stats_table(be):
    print(f"\n{'entry':14s} {'period':>8s} {'runs':>8s} {'avg ns':>9s} {'max ns':>10s} {'max %budget':>12s} {'misses':>7s}")
    for label, period, act, avg, mx, pct, miss in be.stats():
        print(f"{label:14s} {str(period) + ' ms':>8s} {act:8d} {avg:9.1f} {mx:10.0f} {pct:12.2f} {miss:7d}")
    print(f"(cycle counter {be.hz / 1e9:.3f} GHz, calibrated against perf_counter; each time includes two counter reads)")


def realtime(be, seconds):
    print(f"Soft real time on a hosted OS ({sys.platform}), NOT hard real time: ticks are released by spinning on "
          f"time.perf_counter, nothing stops the OS from pausing this process.")
    n, lat = int(seconds * 1000), []
    t0 = time.perf_counter()
    for k in range(n):
        due = t0 + k * 0.001
        while (now := time.perf_counter()) < due: pass
        lat.append(now - due); be.tick()
    print(f"{n} ticks at 1 ms: release jitter max {max(lat) * 1e6:.1f} us, average {sum(lat) / n * 1e6:.1f} us, "
          f"released more than 1 ms late: {sum(x > 0.001 for x in lat)}")


def main(argv):
    if len(argv) < 2:
        sys.exit(__doc__)
    arg = lambda flag, default: argv[argv.index(flag) + 1] if flag in argv and argv.index(flag) + 1 < len(argv) and not argv[argv.index(flag) + 1].startswith("--") else default
    ms = int(arg("--ms", 60_000))
    prog = parse(open(argv[1], encoding="utf-8").read())
    if "--emit" in argv:
        be = JitBackend(prog, arg("--emit", "tempo.o"), arg("--target", None))
        print(f"wrote {arg('--emit', 'tempo.o')} ({os.path.getsize(arg('--emit', 'tempo.o'))} bytes); exported functions: {', '.join(be.exported)}")
    elif "--stats" in argv:
        be = JitBackend(prog)
        be.run_prof(ms); stats_table(be)
    elif "--rt" in argv:
        realtime(JitBackend(prog), float(arg("--rt", 2)))
    elif "--bench" in argv:
        jit, jl, jr = timed(JitBackend, prog, ms)
        py, pl, pr = timed(PyBackend, prog, ms)
        report(jit, prog, ms, jl, jr); report(py, prog, ms, pl, pr)
        a, b = jit.signals(), py.signals()
        worst = max(abs(a[k] - b[k]) / max(1.0, abs(b[k])) for k in a)
        same = a == b and jit.frames() == py.frames() and jit.faults() == py.faults()        # bit for bit
        print(f"\nSame results on both backends: {'YES' if same else 'NO'} (largest relative difference {worst:.2e})")
        print(f"Speed-up of machine code over plain Python: {pr / jr:.0f}x")
        tms = max(ms, 1_000_000)
        cpp = run_cpp(argv[1], ms, tms)
        if cpp:
            same_cpp = cpp["sig"] == a and cpp["can"] == jit.frames()
            same = same and same_cpp
            print(f"C++ ({cpp['cmd']}) gives the same signals and CAN bytes as the JIT after {ms} ticks: {'YES' if same_cpp else 'NO'}")
        j = best_ns(jit.run, tms)
        print(f"\nTiming: best of {REPS} runs of {tms} ticks each, state carried over, loading excluded.")
        print(f"  machine code (JIT): {j:.2f} ns per tick")
        if cpp:
            print(f"  hand-written C++:   {cpp['ns']:.2f} ns per tick   (JIT / C++ = {j / cpp['ns']:.2f})")
        sys.exit(0 if same else 1)
    else:
        be, load_s, run_s = timed(PyBackend if "--py" in argv else JitBackend, prog, ms)
        report(be, prog, ms, load_s, run_s)


if __name__ == "__main__":
    main(sys.argv)
