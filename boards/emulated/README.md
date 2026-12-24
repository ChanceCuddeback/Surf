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
The simulated world waits for each plan.

## What it shows

- **Interrupts.** One strikes 10 000 times per second, at any instruction. It fills a wave while a
  rider empties it, and every item either arrives or is counted as lost.
- **Time** from a real timer that starts over again and again. It never goes back. Riders wake up when
  they should, and a dead sensor is noticed.
- **Shutdown.** An actuator is made safe when an interrupt trips the halt, and when no command comes.
- **The same numbers.** The filters and checks give the same results as on a computer, down to the last
  bit. That is what replaying a recording depends on.
- **Cost.** It counts instructions and bytes, and prints them at the end.

## What it costs

Counted in December 2026 with Rust 1.100, optimized for speed. CI prints the present figures.

| One reading | Instructions | Bytes kept |
|---|---|---|
| `AttitudeFilter`, all 6 axes | 10 388 | 312 |
| `Kalman` with 2 states | 701 | 120 |
| `RollingMean` with 16 readings | 314 | |
| `Checks` with a window of 64 | 730 | 488 |
| through a wave | 152 | 168 for 4 readings |
| swinging up: finding the state, and a plan of 30 steps | 837 000, and 2 343 000 at most | 4 892 |
| of that to find the state, with `Mhe` | 164 000 | 2 012 |
| if a `Ukf` did that | 7 900 | 88 |

So 200 readings per second in the `AttitudeFilter` are about 2 million instructions per second. That
is roughly 3 to 7 % of a chip with 64 MHz.

The plan has to be ready every 25 ms, so the longest one needs a chip with roughly 95 to 190 MHz, at one to
two cycles for each instruction.

## What it does not show

- **Speed.** The emulator counts instructions, not clock cycles. A Cortex-M4F needs one cycle for most
  of them and up to 14 for some, and slow flash adds to that. Expect one to two times as many cycles.
- **Hardware.** There are no sensors, buses, DMA or sleep modes in here.
- **Other chips.** One without a floating point unit needs many times more instructions for the filters.

`src/clock.rs` is a small time driver for any Cortex-M. Use the one of your chip's Embassy crate
instead if there is one, because it is more precise and lets the chip sleep.
