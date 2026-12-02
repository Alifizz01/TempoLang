"""Read Tempo's live signals from the STM32 over ST-Link (hot plug: the chip keeps running).

python stm32/peek.py <STM32_Programmer_CLI.exe> build              print every signal and the tick timing
python stm32/peek.py <STM32_Programmer_CLI.exe> build --step 1.0   write signal `target`, record 256 ms, print the trace
"""
import json, re, struct, subprocess, sys, time

CLI, BUILD = sys.argv[1], sys.argv[2]
sym = json.load(open(BUILD + "/tempo_stm32_symbols.json"))
sym = sym.get("symbols", sym)
addr = lambda n: int(sym[n]["address"], 16)
LO = min(addr(n) for n in sym)
HI = max(addr(n) + sym[n]["size"] for n in sym)


def cli(*args):
    r = subprocess.run([CLI, "-c", "port=SWD", "freq=100", "mode=HOTPLUG", *args], capture_output=True, text=True, errors="replace")
    if r.returncode:
        sys.exit("ST-Link command failed:\n" + r.stdout[-500:])
    return r.stdout


def ram():
    words = []
    for m in re.finditer(r"^0x2000\w+ :((?: [0-9A-Fa-f]{8})+)", cli("-r32", hex(LO), hex(HI - LO + 4)), re.M):
        words += [int(w, 16) for w in m[1].split()]
    return struct.pack(f"<{len(words)}I", *words)


def get(mem, name, fmt):
    return struct.unpack_from(fmt, mem, addr(name) - LO)[0]


def show(mem):
    for n, s in sym.items():
        if n.startswith("S_"):
            v = get(mem, n, "<d" if s["kind"].startswith("f64") else "<q")
            print(f"  {n[2:]:10s} = {v:.6g}   ({s['kind']})")
    for n, s in sym.items():
        if n.startswith("F_"):
            v = get(mem, n, "<q")
            print(f"  fault {n[2:]}: not active" if v < 0 else f"  FAULT {n[2:]}: active since tick {v}")
    print(f"  tick = {get(mem, 'tick', '<q')}, last tick {get(mem, 'tempo_last_cycles', '<I')} cycles, "
          f"max {get(mem, 'tempo_max_cycles', '<I')} cycles (1 ms = 16000), over 1 ms: {get(mem, 'tempo_over_1ms', '<I')}")
    if "tempo_vref_raw" in sym:
        v = get(mem, "tempo_vref_raw", "<I")
        print(f"  ADC raw: internal reference {v} (about 1500 when VREF+ is 3.3 V{f', so VREF+ is about {1.21 * 4095 / v:.2f} V' if 0 < v < 4096 else ''}), last input {get(mem, 'tempo_adc_raw', '<I')}")


if "--step" in sys.argv:
    lo, hi = struct.unpack("<II", struct.pack("<d", float(sys.argv[sys.argv.index("--step") + 1])))
    # arm the trace first, then change the target: the trace then starts before the step
    cli("-w32", hex(addr("tempo_trace_arm")), hex(int(time.time() * 1000) % 0x7FFFFFF0 + 1), "-w32", hex(addr("S_target")), f"0x{lo:08X}", f"0x{hi:08X}")
    time.sleep(0.6)
    mem = ram()
    n = get(mem, "tempo_trace_n", "<I")
    tr = struct.unpack_from(f"<{n}f", mem, addr("tempo_trace") - LO)
    print(f"trace: {n} samples, 1 per ms")
    for i in range(0, n, 8):
        print(f"  {i:3d} ms: " + " ".join(f"{v:5.3f}" for v in tr[i:i + 8]))
show(ram())
