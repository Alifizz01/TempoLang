# Tempo

A prototype language and cyclic kernel for automotive control code. You write tasks that
read like Python, run the script directly, and it executes as machine code.

```
python tempo.py demo.tempo                       # run 60 s of vehicle time
python tempo.py demo.tempo --bench               # JIT vs Python backend vs hand-written C++ (demo.cpp)
python tempo.py demo.tempo --stats               # per-entry run time and budget misses
python tempo.py demo.tempo --rt [SECONDS]        # soft real time: tick once per ms of wall clock (default 2 s)
python tempo.py demo.tempo --emit build/demo.o   # write a native object file (ahead of time)
python test_tempo.py                          # tests
```

`--ms N` sets the number of 1 ms ticks (default 60000). `--py` runs the Python backend only.
Needs Python 3 with `llvmlite` (`pip install llvmlite`). The C++ step of `--bench` needs g++
or clang++ (looked for in `C:\msys64\...\bin`, then on PATH) and is skipped with one line
if none is found.

## Scope

This is a prototype. It runs hosted on a desktop operating system with simulated time and
a simulated CAN bus. It has not run on a microcontroller, it is not real-time, and it is
not safety-certified or AUTOSAR-compliant.

## The idea

A script cannot be as fast as C++ unless it becomes machine code at some point. Tempo hides
that step: when a script is loaded, it is turned into machine code in memory by LLVM (a
JIT). There is no compiler to install, no build command and no output file.

The language is different from general-purpose languages in three ways:

- **Time is part of the language.** You do not write a main loop. You declare tasks with a
  period, an optional offset and an optional time budget, and the built-in kernel runs them.
- **Every task always finishes.** There is no `while`, no recursion and no heap. The only
  loop is `repeat N:` with a fixed count.
- **The bus is part of the language.** A `can` line packs signals into a frame at a period.

## Example

```
signal speed: f64 = 0
signal gear: i32 = 1

every 10 ms offset 2 ms budget 50 us task cruise:
    let err = target - speed
    throttle = clamp(0.08 * err, 0, 1)

can 0x1A0 every 20 ms offset 5 ms: speed as u16 scale 0.01, gear as u8
```

An entry runs when `tick % period == offset` (offset defaults to 0 and must be smaller than
the period; the parser rejects anything else). `budget` is the time one run may take, in
microseconds, decimals allowed; the default is the period. CAN frames have no budget syntax
and use the default.

## Kernel

One tick is 1 ms. Every schedule entry (tasks sorted by period, equal periods in file
order, then CAN frames) has a countdown counter, started at its offset. In each tick, for
each entry: if the counter is 0, run the entry and reload the counter with the period; then
decrement the counter. There is no division or modulo at run time.

The module exports:

- `tempo_tick()`: exactly one tick. A hardware timer interrupt would call this.
- `tempo_run(n)`: `n` ticks. `tempo_tick` is inlined into it (checked in the generated assembly);
  it contains no instrumentation.
- `tempo_run_prof(n)`: the same schedule, with every entry call wrapped in two reads of the
  cycle counter (`llvm.readcyclecounter`, rdtsc on x86). It keeps activations, total
  cycles, maximum cycles and budget misses (cycles > budget) per entry. The budget in cycles
  is written from Python after a 50 ms calibration of the counter against
  `time.perf_counter`, done only when profiling is used.

The Python reference backend keeps the plain `tick % period == offset` form, and the tests
require the JIT to match it bit for bit (no fast-math, no reordering of float operations).

`--stats` times include the two counter reads. On the development laptop every entry of the
demo averages 9 to 13 ns between runs, even the tiny ones, so that figure is mostly the cost of the
reads (not measured separately). The cycle counter also runs while the OS pauses the process, so a maximum far
above the average is usually an interruption by the OS, not the code.

`--rt` calls `tempo_tick` once per millisecond, each release at `t0 + k * 1 ms` by spinning
on `time.perf_counter`, and reports the maximum and average lateness of the release and the
number of ticks released more than 1 ms late. On a desktop OS this gives no guarantee: a
run of 1000 ticks showed an average of 0.7 us and a maximum of 380 us; the maximum is set by
whatever the OS does at that moment.

`--emit` writes the optimised module with `target_machine.emit_object` for the host
processor and prints the exported functions. It has not been linked or run anywhere.

## Measured on the demo

`python tempo.py demo.tempo --bench` on the development laptop (Windows 11, LLVM reports host CPU
znver4, llvmlite 0.50, g++ from MSYS2 ucrt64). Python/JIT run 1 is a single cold run of
60,000 ticks (60 s of vehicle time); the timing rows are the best of 7 runs of 1,000,000
ticks each on the same program with state carried over, loading excluded. The C++ build is
`g++ -O2 -ffp-contract=off`, no fast-math, and is timed the same way inside the program
(`std::chrono`, best of 7).

| Backend | Single cold run, 60,000 ticks | Best of 7, per 1 ms tick |
|---|---|---|
| Machine code (JIT) | 0.67 to 0.70 ms (about 11 ns per tick) | 10.6 to 10.8 ns |
| Hand-written C++ (demo.cpp) | not measured | 10.9 to 11.0 ns |
| Same program on plain Python | 37 to 51 ms (620 to 850 ns per tick) | not measured |

Over three bench runs the JIT was 0.97 to 0.98 times the C++ time; at `--ms 6000000` it was
10.69 ns against 10.92 ns. That is a difference of about 2 %, and these are small numbers
from one machine: read it as "equal", not as "faster than C++". JIT, C++ and the Python
backend gave identical signals and CAN bytes (compared bit for bit; C++ signals are printed
with `%.17g`). Loading (generating and compiling the machine code) took 0.2 to 1.4 s.

The demo is bound by a floating-point dependency chain. The `speed` update in `vehicle`
goes through two multiplications, two additions, a division and a max in every tick, and
the next tick needs the result. Compiled code from LLVM and from g++ lands within 2 % of
each other, which fits a latency limit and not a code quality gap. I did not verify the
chain length with a hardware counter.

Speed changes tried (JIT ns per tick, best of 7 x 1,000,000 ticks, three fresh backends each):

| Change | Before | After | Kept |
|---|---|---|---|
| Countdown counters instead of `srem` per tick | 10.60 | 10.61 | yes (requested; no measurable change on this demo) |
| Entry functions `internal` | 10.61 | 10.62 | yes, for a smaller export list only |
| Static relocation, small code model | 10.61 | 10.63 | no, no gain |
| Static relocation, small code model, host CPU name and features | 10.61 | 10.50 | no: about 1 %, and it ties an emitted object to one CPU |

The generated assembly already keeps the signals in registers across the tick loop with the
entries inlined, which is why the first rows changed nothing. Integer-to-float conversions
(`gear`) sit off the critical chain. Gains from the counters should show with many entries
and short tasks; the demo does not show them.

## How it is built

`tempo.py`, one file:

1. **Parser:** reads the indented script into signals, tasks and CAN frames.
2. **Reference backend:** runs the program on plain Python. Slow, simple, the truth to
   check against.
3. **JIT backend:** emits LLVM IR for every task, CAN frame and the kernel functions above,
   optimises it and maps it into memory.
4. **Command line:** bench, stats, soft real time, object file output.

`demo.cpp` is the hand-written C++ version of `demo.tempo`; `test_tempo.py` holds the checks
(JIT equals Python in one run and in uneven chunks, offsets, budgets, nesting, profiled
kernel, budget 0, parser errors).

## Running on an STM32

`python tempo.py demo.tempo --emit build/m4.o --target cortex-m4` writes an ELF object for
thumbv7em-none-eabi, CPU cortex-m4, soft-float ABI: the Cortex-M4 FPU is single precision and
Tempo arithmetic is 64-bit double, so doubles go through the libgcc routines. The profiled
kernel (cycle counter) is left out of this object.

`python stm32/build.py [script.tempo]` (default `demo.tempo`) emits that object, compiles
`stm32/startup.c` (vector table, reset handler, SysTick at 1 ms from the 16 MHz HSI, DWT cycle
counter) and links it with `stm32/link.ld` using the `arm-none-eabi-gcc` that ships with
STM32CubeIDE (found by glob). Targets: STM32F405/F407, 64 KB flash and 64 KB RAM used. It writes
`build/tempo_stm32.elf` and `.bin`, `build/tempo_stm32_symbols.json` (address, size and type of
every signal, `tick`, CAN buffer, counter and timing variable) and `build/tempo_stm32_expected.json`
(the bytes the laptop JIT holds after exactly 60000 ticks). The SysTick handler calls `tempo_tick`
until `tick` reaches 60000, then sets `tempo_done` to 0xD0FE.

Verification on the chip is done by reading RAM over the debugger and comparing it with the
expected file: `python stm32/verify.py <STM32_Programmer_CLI.exe> build` (ST-Link, hot plug, the
chip is not stopped or reset).

Measured once on an STM32F405/F407 board (device ID 0x413, 16 MHz internal clock, no operating
system), flashed over ST-Link: after 60000 ticks every signal, the tick counter, the CAN bytes and
the frame count were bit for bit the same as on the laptop JIT. One tick took at most 7361 CPU
cycles (0.46 ms of the 1 ms period), and no tick ran over 1 ms. The tick is slow because doubles
are computed in software on this chip. Nothing is connected to the pins: the vehicle is still a
formula and no CAN frame leaves the chip.

## Limits and next steps

- Hosted on a desktop OS: simulated time, simulated CAN, no preemption (a running entry is
  never interrupted by another), not real-time, not certified.
- Deadline check is a measurement after the fact (a miss is counted when an entry has
  already finished); nothing stops an entry that runs too long.
- Budget misses are measured with the cycle counter, which includes OS interruptions.
- All arithmetic is 64-bit float; integer signals convert when written.
- Tasks cannot call each other; there are no arrays or structs.
- A real control unit needs more than the STM32 build above (clock tree, real CAN driver, watchdog).
