# Emulated chip

Riders on a Cortex-M4F with 128 KB of RAM, without having one. [QEMU](https://www.qemu.org) emulates
the chip. CI runs this for every change.

```sh
rustup target add thumbv7em-none-eabihf
# QEMU is in the package `qemu-system-arm` on Debian and Ubuntu, and `qemu` in Homebrew.
cargo run --release --target thumbv7em-none-eabihf
cargo test # the computer's half: the same numbers
```

`cargo run --release --bin cartpole --target thumbv7em-none-eabihf` balances a simulated pendulum on a
cart, with the riders of `demo/cartpole`. That is what a program for a real board would look like: it starts
a clock, launches the riders, and reports.

`--bin swingup` swings the pendulum up from hanging down, by planning ahead, and counts what a plan costs.
The simulated world waits for each plan, so this shows the cost and not the timing.

`--bin deadlines` holds up something that falls over by itself, with a loop inside of an interrupt that runs 1000
times per second. It follows plans that an `Mpc` makes in the background. Then the solver misbehaves in every
way that we could think of. The run fails if a single command is late.

| The solver | Commands | From the fallback | Longest delay | On the solver's executor |
|---|---|---|---|---|
| is fine | 1000 | 0 | 39 µs | 1 µs late |
| takes 20 ms longer for each portion | 1035 | 0 | 39 µs | 39 ms late |
| blocks the processor for 300 ms | 1211 | 826 | 39 µs | 299 ms late |
| gets nonsense | 1000 | 1000 | 13 µs | on time |
| never finishes | 1001 | 1001 | 14 µs | 2 ms late |

The last column is what would happen without an interrupt.

## What it shows

- **Interrupts.** One strikes 10 000 times per second, at any instruction. It fills a wave while a
  rider empties it, and every item either arrives or is counted as lost.
- **Time** from a real timer that starts over again and again. It never goes back. Riders wake up when
  they should, and a dead sensor is noticed.
- **Shutdown.** An actuator is made safe when an interrupt trips the halt, and when no command comes.
- **The same numbers.** The filters and checks give the same results as on a computer, down to the last
  bit. That is what replaying a recording depends on.
- **Deadlines** that hold next to a solver that does not keep its own.
- **Cost.** It counts instructions and bytes, and prints them at the end.

## What it costs

Counted in December 2026 with Rust 1.101, optimized for speed. CI prints the present figures.

| One reading | Instructions | Bytes kept |
|---|---|---|
| `AttitudeFilter` of Trimline, all 6 axes | 8 200, and 22 000 ten times per second | 512 |
| `Kalman` of skeg with 2 states | 1 214 | 136 |
| `RollingMean` with 16 readings | 314 | |
| `Checks` with a window of 64 | 742 | 488 |
| through a wave | 152 | 168 for 4 readings |
| swinging up: finding the state, and a plan of 30 steps | 1 009 000, and 1 725 000 at most | 7 268 |
| of that to find the state, with `Mhe` | 149 000 | 2 492 |
| if a `Ukf` did that | 10 600 | 236 |

So 200 readings per second in the `AttitudeFilter` are about 1.5 million instructions per second. That
is roughly 2 to 5 % of a chip with 64 MHz.

The plan has to be ready every 25 ms, so the longest one needs a chip with roughly 70 to 140 MHz, at one to
two cycles for each instruction.

## What it does not show

- **Speed.** The emulator counts instructions, not clock cycles. A Cortex-M4F needs one cycle for most
  of them and up to 14 for some, and slow flash adds to that. Expect one to two times as many cycles.
- **The longest delay of a real chip.** The timer here only strikes between two instructions, and nothing else blocks
  interrupts for long. A radio stack might.
- **Hardware.** There are no sensors, buses, DMA or sleep modes in here.
- **Other chips.** One without a floating point unit needs many times more instructions for the filters.

`src/clock.rs` is a small time driver for any Cortex-M. Use the one of your chip's Embassy crate
instead if there is one, because it is more precise and lets the chip sleep.
