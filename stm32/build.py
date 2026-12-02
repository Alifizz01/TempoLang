"""python stm32\build.py [script.tempo]  ->  build\tempo_stm32.{elf,bin}, tempo_stm32_symbols.json, tempo_stm32_expected.json"""
import glob, json, os, re, struct, subprocess, sys
HERE = os.path.dirname(os.path.abspath(__file__)); ROOT = os.path.dirname(HERE); OUT = os.path.join(ROOT, "build")
sys.path.insert(0, ROOT)
import tempo
TICKS = 60000                                       # kernel stops at exactly this tick (-DTEMPO_TICKS)
script = sys.argv[1] if len(sys.argv) > 1 else os.path.join(ROOT, "demo.tempo")
bins = glob.glob(r"C:\ST\STM32CubeIDE_2.0.0\STM32CubeIDE\plugins\*gnu-tools-for-stm32*\tools\bin")
if not bins:
    sys.exit("arm-none-eabi-gcc not found under C:/ST/STM32CubeIDE_2.0.0/STM32CubeIDE/plugins")
tool = lambda n: os.path.join(bins[0], f"arm-none-eabi-{n}.exe")
env = {**os.environ, "PATH": bins[0] + os.pathsep + os.environ["PATH"]}
run = lambda cmd: subprocess.run(cmd, env=env, check=True, capture_output=True, text=True).stdout
os.makedirs(OUT, exist_ok=True)
obj, elf, binf = (os.path.join(OUT, n) for n in ("tempo_stm32_kernel.o", "tempo_stm32.elf", "tempo_stm32.bin"))

prog = tempo.parse(open(script, encoding="utf-8").read())
tempo.JitBackend(prog, obj, "cortex-m4")
cpu = ["-mcpu=cortex-m4", "-mthumb", "-mfloat-abi=soft"]
run([tool("gcc"), *cpu, "-Os", "-ffreestanding", "-nostartfiles", f"-DTEMPO_TICKS={TICKS}", os.path.join(HERE, "startup.c"), obj,
     "-T", os.path.join(HERE, "link.ld"), "-Wl,--gc-sections", "-Wl,-Map=" + elf[:-4] + ".map", "-o", elf, "-lm", "-lgcc"])
run([tool("objcopy"), "-O", "binary", elf, binf])
print(run([tool("size"), elf]), end="")

# symbols: nm -S gives address and size
nm = {}
for line in run([tool("nm"), "-S", elf]).splitlines():
    w = line.split()
    if len(w) == 4: nm[w[3]] = (int(w[0], 16), int(w[1], 16))
sym, kinds = {}, {}
def add(name, kind):
    a, size = nm[name]; sym[name] = {"address": f"0x{a:08X}", "size": size, "kind": kind}; kinds[name] = kind
for n, (ty, _) in prog["signals"].items():
    add("S_" + n, "f64" if ty == "f64" else f"int64 ({ty})")
add("tick", "int64")
for k in range(len(prog["can"])):
    add(f"CAN_{k}", "bytes8"); add(f"CNT_{k}", "int64")
for n in ("tempo_last_cycles", "tempo_max_cycles", "tempo_over_1ms", "tempo_done"):
    add(n, "uint32")
json.dump(sym, open(os.path.join(OUT, "tempo_stm32_symbols.json"), "w"), indent=1)

# expected: laptop JIT after exactly TICKS ticks, raw little-endian bytes as they should sit in RAM
be = tempo.JitBackend(prog); be.run(TICKS)
exp = {}
for n, v in be.signals().items():
    f = kinds["S_" + n] == "f64"
    exp["S_" + n] = {"hex": struct.pack("<d" if f else "<q", v if f else int(v)).hex(), "value": v}
exp["tick"] = {"hex": struct.pack("<q", TICKS).hex(), "value": TICKS}
for k, (cnt, data) in enumerate(be.frames()):
    exp[f"CAN_{k}"] = {"hex": data.hex(), "value": list(data)}
    exp[f"CNT_{k}"] = {"hex": struct.pack("<q", cnt).hex(), "value": cnt}
exp["tempo_done"] = {"hex": struct.pack("<I", 0xD0FE).hex(), "value": 0xD0FE}
json.dump({"ticks": TICKS, "expected": exp}, open(os.path.join(OUT, "tempo_stm32_expected.json"), "w"), indent=1)
print(f"wrote {elf}, {binf}, symbols and expected json ({TICKS} ticks)")
