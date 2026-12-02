"""Read Tempo's RAM from the STM32 over ST-Link (hot plug, no reset) and compare with the laptop JIT."""
import json, re, struct, subprocess, sys, time

CLI, BUILD = sys.argv[1], sys.argv[2]
sym = json.load(open(BUILD + r"\tempo_stm32_symbols.json"))
exp = json.load(open(BUILD + r"\tempo_stm32_expected.json"))["expected"]
sym = sym.get("symbols", sym)


def ram():
    out = subprocess.run([CLI, "-c", "port=SWD", "freq=100", "mode=HOTPLUG", "-r32", "0x20000000", "0x78"],
                         capture_output=True, text=True, errors="replace").stdout
    words = []
    for m in re.finditer(r"^0x2000\w+ :((?: [0-9A-Fa-f]{8})+)", out, re.M):
        words += [int(w, 16) for w in m[1].split()]
    if len(words) < 30:
        sys.exit("read failed:\n" + out[-600:])
    return struct.pack(f"<{len(words)}I", *words)


def get(mem, name):
    s = sym[name]
    a = int(s["address"], 16) - 0x20000000
    return mem[a:a + s["size"]]


for _ in range(40):
    mem = ram()
    tick = struct.unpack("<q", get(mem, "tick"))[0]
    done = struct.unpack("<I", get(mem, "tempo_done"))[0]
    print(f"tick = {tick}, done flag = {done:#x}", flush=True)
    if done == 0xD0FE:
        break
    time.sleep(3)
else:
    sys.exit("chip never reached the tick limit")

bad = 0
for name, e in exp.items():
    got = get(mem, name).hex()
    ok = got == e["hex"]
    bad += not ok
    shown = struct.unpack("<d", get(mem, name))[0] if sym[name].get("kind", "").startswith("f64") else got
    print(f"  {name:12s} chip {got}  laptop {e['hex']}  {'SAME' if ok else 'DIFFERENT'}  ({shown if ok else e['value']})")
u = lambda n: struct.unpack("<I", get(mem, n))[0]
print(f"tick time on chip: last {u('tempo_last_cycles')} cycles, max {u('tempo_max_cycles')} cycles "
      f"(1 ms = 16000 cycles at 16 MHz), ticks over 1 ms: {u('tempo_over_1ms')}")
print("RESULT:", "ALL SAME" if not bad else f"{bad} DIFFERENT")
sys.exit(1 if bad else 0)
