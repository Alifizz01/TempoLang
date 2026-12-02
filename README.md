# Tempo

A prototype language and cyclic kernel for automotive control code. You write tasks that
read like Python, run the script directly, and it executes as machine code.

```
python tempo.py demo.tempo                       # run 60 s of vehicle time
python tempo.py demo.tempo --bench               # JIT vs Python backend vs hand-written C++ (demo.cpp)
python tempo.py demo.tempo --stats               # per-entry run time and budget misses
python tempo.py demo.tempo --rt [SECONDS]        # soft real time: tick once per ms of wall clock (default 2 s)
python tempo.py demo.tempo --emit build/demo.o   # write a native object file (ahead of time)
python test_tempo.py                             # tests
python stm32/build.py rc.tempo                   # firmware image for an STM32F405/F407 (see "Hardware test")
```

`--ms N` sets the number of 1 ms ticks (default 60000). `--py` runs the Python backend only.
Needs Python 3 with `llvmlite` (`pip install llvmlite`). The C++ step of `--bench` needs g++
or clang++ (looked for in `C:\msys64\...\bin`, then on PATH) and is skipped with one line
if none is found.

## Scope

This is a prototype. It runs in two places: on a desktop (JIT, simulated time, simulated CAN
bus) and with no operating system on one microcontroller board, an STM32F405/F407. On the chip
the 1 ms tick comes from a hardware timer and ADC inputs and PWM outputs are real pins; CAN
frames are still only packed into memory. It has been tested on that one board (see "Hardware
test: setup and proof"). It is not safety-certified and not AUTOSAR-compliant.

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

Faults and a safe state are part of the language (details under "Inputs, outputs and the RC loop"):

```
output drive: pwm PA8 safe 0
fault loop_open

every 1 ms task control:
    when err_abs > 0.2 for 200 ms:
        raise loop_open
```

## Kernel

One tick is 1 ms. Every schedule entry (normal tasks sorted by period, equal periods in file
order, then CAN frames, then sim tasks) has a countdown counter, started at its offset. In each
tick, for each entry: if the counter is 0, run the entry and reload the counter with the period;
then decrement the counter. There is no division or modulo at run time.

The order inside one tick, on every backend:

1. normal tasks, sorted by period, equal periods in file order;
2. only if the script declares faults: if any fault is active, every output signal is set to its
   safe value. The signal itself is overwritten, so tasks, CAN frames, the debugger and the pin
   all see the safe value. This step is not a schedule entry and has no statistics;
3. CAN frames;
4. sim tasks (host backends only, see below), sorted by period, equal periods in file order;
5. the tick counter is incremented.

Sim tasks run last because on the chip the outside world also reacts after the outputs are
written. A script that declares no fault gets no code for step 2.

State per fault: an integer with the tick of first occurrence, -1 while the fault is not active
(`F_<name>` in the JIT and in the cortex-m4 object), and one flag `fault_any` (0 or 1). A fault
stays active until the program restarts. Each `when ... for N ms` statement has a hidden integer
counter that starts at 0.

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
kernel, budget 0, parser errors, inputs and outputs, the sim task).

`stm32/` holds the microcontroller part: `startup.c` (vector table, timer interrupt), `link.ld`,
`build.py` (object file, generated pin code, link), `verify.py` (compare the chip's memory with
the laptop result) and `peek.py` (read live signals, change the target, read a trace).
`rc.tempo` is the script for the hardware loop, and `docs/` holds the photo and the raw
measurements of the hardware test.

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
are computed in software on this chip. In this first test nothing was connected to the pins: the
vehicle is a formula and no CAN frame leaves the chip. The test with real pins is described below.

## Inputs, outputs and the RC loop

These lines connect a script to pins (supported on the STM32F405/F407 build; plain signals on the host):

```
input NAME: adc PA3                  # read-only f64, volts 0..3.3
output NAME: pwm PA8 safe 0          # f64, duty 0..1; safe value while a fault is active
every 1 ms sim task NAME:            # host only, may write inputs
```

- `input ... adc PA1..PA7`: ADC1 channel = pin number, 12 bit, 480 sample cycles. Each tick the firmware also
  converts the internal 1.21 V reference (channel 17) and scales the reading with it and the factory value
  VREFINT_CAL, so a VREF+ that is not exactly 3.3 V cancels out. The kernel reads every input before the tasks
  of each tick. A normal task that writes an input is a parse error. PA0 is rejected (the board's button).
- `output ... pwm PA8..PA11`: TIM1 channels 1 to 4, alternate function 1, 16 kHz (16 MHz, ARR 999).
  Tasks can read and write it; after the tasks of each tick the duty is clamped to 0..1 and written to the
  timer (the signal itself is not altered).
- `every N ms [offset M ms] sim task NAME:` exists only on the host backends (JIT and Python) and is left out of
  the cortex-m4 object. It models the outside world so the same script runs on the laptop. Ordering stays by
  period, stable.
- `safe V` on an output: V is a number from 0 to 1, default 0. While any fault is active the kernel writes V to
  the output signal every tick, after the tasks (see "Kernel"). `safe` on an input, or a value outside 0..1, is a
  `SyntaxError`.
- Any other pin or mode is a `SyntaxError` with the line number. On the host, inputs and outputs start at 0.

Faults and the duration operator:

```
fault NAME                           # top level: declares a latched fault
raise NAME                           # statement in a normal task, at any nesting depth
when COND for N ms:                  # optional else: block
```

- `fault NAME` declares a fault. The name must not be used by a signal, input, output or another fault. The order
  of declaration is kept.
- `raise NAME` makes the fault active if it is not active yet and stores the current tick as its first occurrence.
  Faults are latched: they stay active until the program restarts. Raising an undeclared fault, or raising in a
  sim task (it does not exist on the chip), is a `SyntaxError`.
- `when COND for N ms:` is allowed only as a direct statement of a task body, not inside `when`, `else` or
  `repeat`. N must be greater than 0 and a multiple of the task period; need = N / period. The statement has a
  hidden counter: on every run of the task, counter = min(counter + 1, need) if COND is non-zero, else 0. The
  block runs if counter >= need, otherwise the `else:` block runs. With a 1 ms task and `for 5 ms` the block first
  runs in the fifth consecutive run in which COND is true. It is also allowed in sim tasks.
- Both backends have `faults()`, which returns `{name: tick or None}` in declaration order, and
  `set(name, value)`, which writes a signal from outside (float for f64 signals, `int(value)` for the integer and
  bool signals; an unknown name is a `KeyError`). The command-line report prints one line per fault:
  `fault NAME: not active` or `FAULT NAME: active since tick N`. `--bench` also requires the faults of both
  backends to be equal.
- On the STM32 build, `stm32/build.py` adds every `F_<name>` and `fault_any` to the symbols json, and
  `stm32/peek.py` prints the fault lines after the signals. `startup.c` is unchanged: the override happens inside
  `tempo_tick`, which is called between `io_read` and `io_write`.

`rc.tempo` is the first closed loop: an integral controller drives PA8 so that the voltage measured on PA3
reaches the signal `target` (2.0 V at start). PA10 is an indicator output that is fully on while the voltage is
within 0.05 V of the target. `python tempo.py rc.tempo --ms 2000` runs it on the laptop with the sim task `rc`
standing in for the circuit (volts within 0.01 of 2.0 after 2000 ticks, checked in `test_tempo.py`); on the chip
the sim task is absent and the real pins are used.

`rc.tempo` declares the fault `loop_open` and raises it when `err_abs` stays above 0.2 V for 200 ms. `drive` and
`ok` have `safe 0`, so from then on both outputs are forced to 0 every tick. On the laptop the signal `wire_off`
plays a disconnected measuring wire: with `set("wire_off", 1)` the sim task makes `volts` read 1.07 V, and the
fault is raised in the 200th run in a row that sees the wrong reading (tick 1200 when set before tick 1000, checked
in `test_tempo.py` on both backends). The same happens with an unreachable target (`set("target", 5.0)` before tick
1000 gives tick 1199). The `node` signal holds the simulated capacitor voltage.

`python stm32/build.py rc.tempo` generates `build/tempo_io.c` (clock enables, pin modes by read-modify-write on the
used pins only, TIM1, ADC1 with a bounded wait, and the read and write functions). A script with I/O runs without
a tick limit and gets no expected json. Its `build/tempo_stm32_symbols.json` also lists a trace of the first input:
`tempo_trace` (256 floats, one per tick), restarted whenever the debugger writes a new value to `tempo_trace_arm`,
with `tempo_trace_n` the number stored (256 = finished), and the last raw ADC readings (`tempo_vref_raw`,
`tempo_adc_raw`). `stm32/peek.py` reads all of it from the running chip.

## Hardware test: setup and proof

![The test setup: STM32F4 board, ST-Link V2 and the RC circuit on a breadboard, indicator LED lit](docs/stm32_rc_setup.jpg)

Photo of the test on 2026-12-02 (cropped, background blurred). The board (left) runs `rc.tempo` with no operating system. On the breadboard are
the resistor and the capacitor it controls and the indicator LED, which is lit because the script reports that the
voltage is on target. The ST-Link V2 (top) is only used to flash the chip and to read its memory while it runs.

### Setup

| Part | Used in the test |
|---|---|
| Board | STM32F4 board with a 100-pin chip (silk screen "STM32F4XX"). The ST-Link reports device ID 0x413 (STM32F405/F407 family), 1 MB flash. Powered over USB-C. |
| Debugger | ST-Link V2 (firmware V2J46S7) on the SWD header: GND, SWDIO, SWCLK, at 100 kHz. |
| Circuit | PA8 -> resistor -> node. Node -> 0.1 uF (marked 104) -> GND. Node -> PA3. PA10 -> 330 Ohm -> LED -> GND. |
| Software | Windows 11, Python 3.13, llvmlite 0.50, STM32CubeIDE 2.0.0 for `arm-none-eabi-gcc` and `STM32_Programmer_CLI` (v2.21.0). |

The resistor was meant to be 100 kOhm (time constant 10 ms with 0.1 uF). Its value on the breadboard was not
measured, and the traces below say the real time constant is about 5.4 ms.

```
python stm32/build.py rc.tempo
STM32_Programmer_CLI -c port=SWD freq=100 mode=HOTPLUG -halt -w build/tempo_stm32.bin 0x08000000 -v -rst
python stm32/peek.py <STM32_Programmer_CLI.exe> build               # live signals, the chip keeps running
python stm32/peek.py <STM32_Programmer_CLI.exe> build --step 1.0    # write `target`, read back a 256 ms trace
```

### Results: control loop

Measured with the firmware of commit 935dead, before the fault handling was added. Everything here was read from the running chip over the debugger. The raw output and the computed summary are in
[`docs/stm32_rc_proof.txt`](docs/stm32_rc_proof.txt).

| Target | Measured on PA3 | PWM duty used | Ideal duty (target / 3.3) |
|---|---|---|---|
| 1.0 V | 1.000 V | 30.19 % | 30.30 % |
| 2.0 V | 2.000 V | 60.40 % | 60.61 % |
| 2.5 V | 2.505 V | 75.48 % | 75.76 % |

- **Steps.** The target was changed while the chip ran (2.0 to 1.0 V, 1.0 to 2.5 V, and from saturation back to
  2.0 V). Each time the voltage was inside 0.05 V of the new target 33 to 35 ms after the step and stayed there;
  it went at most 0.013 to 0.016 V past the target.
- **Limit and indicator.** With an unreachable target of 5 V the duty went to 100 %, the node sat at 3.318 V,
  `ok` became 0 and the LED went dark. Back at 2.0 V the LED lit again (seen by eye). With the fault handling
  added afterwards, an unreachable target raises a fault after 200 ms instead; see the fault test below.
- **Timing.** One tick (two ADC conversions, the calibration, the control task in software doubles, two PWM
  updates) took at most 4550 of the 16000 cycles in 1 ms. No tick ran over 1 ms in the 697 s since the last reset.
- **Reference.** The internal reference read 1491 to 1492 counts, which puts VREF+ at about 3.32 V.
- **Model against chip.** The laptop model in `rc.tempo` uses a per-tick factor of 0.1 (10 ms). It predicts about
  8 % overshoot and differs from the recorded traces by 43 to 63 mV rms; the chip showed about 1 % overshoot.
  With the factor fitted to the traces (0.165 to 0.175, a time constant of 5.2 to 5.5 ms) the same model follows
  all three recorded steps within 2.3 to 4.1 mV rms. The structure of the model fits the hardware; the part
  values on the breadboard do not match the nominal ones.

What this does not show: it is one board and one afternoon, on a 3.3 V RC circuit and not on an actuator. All
voltages were measured by the chip's own ADC, calibrated against its internal reference; no multimeter or
oscilloscope confirmed them.

### Results: fault test

Firmware built from `rc.tempo` with the fault `loop_open`. The raw output and the computed summary are in
[`docs/stm32_fault_proof.txt`](docs/stm32_fault_proof.txt).

- **Unreachable target, timed.** The debugger wrote a target of 5 V while the trace was running. The voltage went
  to 3.31 to 3.32 V with the duty at 100 % and stayed there. 199 ms after the first sample that left 2.0 V it
  started to fall (3.318 V, then 2.785 V one tick later) and was below 0.05 V 29 ms after that. The chip then
  reported `FAULT loop_open: active since tick 21408`, `drive` = 0 and `ok` = 0.
- **Latched.** With the target back at 2.0 V the fault stayed active and the output stayed off. A restart cleared it.
- **Measuring wire pulled by hand.** The LED went dark, and the chip reported the fault (tick 230362) and
  `drive` = 0 while the open pin read 0.85 V. With the wire plugged back the pin read the real 0.004 V, the fault
  was still active and the LED stayed dark. After the RST button the loop ran again at 2.000 V with the LED on.
- **Cost.** The longest tick went from 4550 to 4634 cycles.

Not explained: in the timed trace the two samples after the debugger write read 1.786 and 1.893 V before the
rise. A loose contact on the breadboard showed up a few minutes later and is the likely cause; this was not
established. The reaction time of the test by hand was not measured; only the timed test has a trace.

### Bring-up notes

- The firmware that came on the board did not answer on SWD while it ran ("Unable to get core ID"). Tying BOOT0
  to 3V3 and pressing reset starts the system bootloader, which does. The old firmware (1268 bytes used) was
  read out as a backup before flashing; it is not in this repository.
- The pin labels on the two-row headers are easy to misread, and photos did not settle it. The pins were found
  electrically: one pin driven high from the debugger, an LED with its 330 Ohm resistor as the tester. PA1 could
  not be found that way, so the measurement moved to PA3.
- The first capacitor was marked 10 (10 pF) instead of 104 (0.1 uF). The loop still held the target, but on an
  unsmoothed reading: 81 % duty for 2.0 V and jumps of up to 0.38 V within 1 ms.
- When the measuring wire came loose, the pin floated at about 1.07 V and the controller drove the output to
  100 % and kept it there. Nothing detected it. The fault handling was added because of this and is tested
  above with the same wire.
- Pausing SysTick from the debugger leaves the core asleep in `wfi`; the debugger then loses the chip until a
  reset. A flash erase failed twice and worked on the next attempt.

## Limits

- On the desktop: simulated time and simulated CAN, not real-time.
- On the chip: one board family, the 16 MHz internal clock, ADC inputs on PA1..PA7 and PWM outputs on
  PA8..PA11 only. CAN frames are packed into memory and never leave the chip.
- Fault handling covers only what the script declares. There is no watchdog, a fault is cleared only by a
  restart, and faults are not stored across a reset.
- No preemption: a running entry is never interrupted by another, so everything must fit into one 1 ms tick.
- The deadline check is a measurement after the fact (a miss is counted when an entry has already finished);
  nothing stops an entry that runs too long. On the desktop the cycle counter includes OS interruptions.
- All arithmetic is 64-bit float, computed in software on the chip; integer signals convert when written.
- Tasks cannot call each other; there are no arrays, structs, lookup tables or state machines.
- Not safety-certified and not AUTOSAR-compliant. LLVM, llvmlite and Python are not qualified tools.

## Roadmap

The order I would build it in. Every step has a test that can run on the breadboard above.

1. **Faults and a safe state in the language.** Done on 2026-12-02, see "Results: fault test": the duration
   operator, named latched faults with the tick of first occurrence, and a safe value per output. Still open from
   this step: the hardware watchdog (first check that it does not block flashing over a debug connection without
   a reset line), a valid range per input as a shorthand, faults readable in expressions, a deliberate way to
   clear a fault, and fault storage that survives a reset.
2. **A knob, a button and a serial line.** A potentiometer on a second ADC input as the target (the language
   already allows it), a button as a digital input to acknowledge a fault, and text output of signals and faults
   over a serial line to a USB adapter, so the chip can be watched without the debugger. Done when the loop is
   operated by hand while the laptop only listens.
3. **Scenario tests that run on the laptop and on the chip.** The step tests above were typed by hand. Planned:
   `scenario` blocks in the script (set a signal at a time, expect a condition at a time), run by one command on
   the Python backend, on the JIT with the sim tasks and on the chip, with a report of the difference between the
   simulated and the measured trace. Done when one command reproduces `docs/stm32_rc_proof.txt` and
   `docs/stm32_fault_proof.txt` and fails if the chip leaves the expected band. The 5.4 ms against 10 ms mismatch
   above is what such a report should show.
4. **Timing checked before flashing, and measured from outside.** Every task has a bounded run time by
   construction, and the chip already measures each tick. Planned: measure every entry separately on the chip,
   keep its worst case, refuse to build when the worst cases of one tick do not fit the period, and treat a budget
   miss on the chip as a fault. A logic analyzer on the PWM pin and on a pin toggled every tick gives tick jitter
   and reaction times without relying on the counters inside the chip. Done when a script that cannot meet 1 ms
   is rejected with the numbers.
5. **Real CAN.** Planned: the CAN controller of the chip in loop-back mode first, then a transceiver and a second
   node on the bus; export of the frame layout as a DBC file so standard tools can decode it; CAN signals as
   inputs with a timeout that raises a fault. A real bus needs the crystal on the board instead of the internal
   clock.
6. **Speed on the chip.** Adding the second ADC conversion and the calibration raised the tick from about 2600 to
   about 4550 cycles, and the arithmetic is software doubles. Planned: a single-precision type (`f32`) so the
   floating-point unit of the chip does the work, with the reference backend rounding the same way; conversions
   started by a timer instead of waited for in the tick; the 168 MHz clock.
7. **More language for real control code.** Lookup tables with interpolation, state machines, pure functions,
   integer and fixed-point types, physical units checked at compile time.
8. **A real actuator.** A motor through a motor driver with its own supply, and a speed measurement as the input.
   It is the first load that a wrong output can damage, so it comes after the faults, the watchdog and the
   timing check.
9. **Preemption when one tick is not enough.** Fixed-priority preemption with inputs latched at release and
   outputs published at the deadline (logical execution time, as in the Giotto language), so that results stay
   identical on the laptop and on the chip.
10. **From requirement to script.** The long-term idea: a person states the behaviour and the acceptance
    scenarios, a language model drafts the Tempo script, and the fault rules, the scenario tests and the timing
    check (steps 1, 3 and 4) decide whether it is accepted. It always terminates by construction, it must fit its
    time budget, and it must pass the scenarios in simulation and on the hardware. Specification, scenarios,
    hardware and the safety argument stay with people. The restrictions of the language are what make generated
    code checkable.

Related work: time-triggered and synchronous languages (Giotto, Lustre and SCADE), model-based code generators
(Simulink with Embedded Coder) and the cyclic languages of IEC 61131-3 already do this kind of thing in industry.
Tempo is a small textual take on the same idea, in which one script runs on a reference interpreter, on a JIT
and on the target, and the three are compared against each other.
