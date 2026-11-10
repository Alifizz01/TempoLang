# Takt

A prototype language and cyclic kernel for automotive control code. You write tasks that
read like Python, run the script directly, and it executes as machine code.

```
python takt.py demo.tk            # run 60 s of vehicle time
python takt.py demo.tk --bench    # run on both backends, compare results and speed
```

Needs Python 3 with `llvmlite` (`pip install llvmlite`).

## Scope

This is a prototype. It runs hosted on a desktop operating system with simulated time and
a simulated CAN bus. It has not run on a microcontroller, it is not real-time, and it is
not safety-certified or AUTOSAR-compliant.

## The idea

A script cannot be as fast as C++ unless it becomes machine code at some point. Takt hides
that step: when a script is loaded, it is turned into machine code in memory by LLVM (a
JIT). There is no compiler to install, no build command and no output file.

The language is different from general-purpose languages in three ways:

- **Time is part of the language.** You do not write a main loop. You declare tasks with a
  period (`every 10 ms task cruise:`), and the built-in kernel runs them.
- **Every task always finishes.** There is no `while`, no recursion and no heap. The only
  loop is `repeat N:` with a fixed count.
- **The bus is part of the language.** A `can` line packs signals into a frame at a period.

## Example

```
signal speed: f64 = 0
signal gear: i32 = 1

every 10 ms task cruise:
    let err = target - speed
    throttle = clamp(0.08 * err, 0, 1)

can 0x1A0 every 20 ms: speed as u16 scale 0.01, gear as u8
```

## Measured on the demo

`python takt.py demo.tk --bench` on the development laptop, 60 s of vehicle time
(60,000 kernel ticks):

| Backend | Run time | Per 1 ms tick |
|---|---|---|
| Machine code (JIT) | 0.76 ms | 13 ns |
| Same program on plain Python | 41.6 ms | 694 ns |

Both backends produced identical signal values and CAN bytes; the benchmark fails if they
differ. Loading (generating the machine code) took about 0.4 s. There is no comparison
with hand-written C++ yet.

## How it is built

`takt.py`, one file:

1. **Parser:** reads the indented script into signals, tasks and CAN frames.
2. **Reference backend:** runs the program on plain Python. Slow, simple, the truth to
   check against.
3. **JIT backend:** emits LLVM IR for every task and for the kernel loop, optimises it and
   maps it into memory.
4. **Kernel:** one tick is 1 ms. On each tick, every task whose period divides the tick
   runs, shortest period first.

## Limits and next steps

- All arithmetic is 64-bit float; integer signals convert when written.
- No per-task time measurement or deadline check yet.
- Tasks cannot call each other; there are no arrays or structs.
- To run on a real control unit, the same IR would be built ahead of time for the target
  processor and the tick would come from a hardware timer.
