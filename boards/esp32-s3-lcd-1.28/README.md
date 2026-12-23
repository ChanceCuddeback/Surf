# An artificial horizon on the Waveshare ESP32-S3-LCD-1.28

The board has a motion sensor and a round screen. This program shows how the board is held, like
the instrument in an airplane.

```text
motion sensor -> RAW -> attitude filter -> ATTITUDE -> screen
                  |
                  +---> log, once per second
```

> **Status:** it compiles, and CI checks that. It has never run on a real board. The filter and the
> drawing are tested on a computer.

## See it without the board

```sh
cd demo
cargo run --bin horizon
```

This moves a simulated board and writes what the screen would show to `demo/horizon.png`.

## Run it

The ESP32-S3 needs Espressif's version of Rust. Install it once, and the tool that writes programs
to the chip:

```sh
cargo install espup espflash --locked
espup install
. ~/export-esp.sh   # in every new terminal, not needed on Windows
```

Connect the board with USB-C, and then:

```sh
cd boards/esp32-s3-lcd-1.28
cargo run --release
```

For the **touch** version of the board (ESP32-S3-Touch-LCD-1.28), add `--features touch`. Its screen
is connected to other pins, so with the wrong setting it stays dark.

If the board is not found, hold BOOT, press RESET, let go of both, and try again.

## Set how the sensor is mounted

Waveshare does not say which way the sensor's axes point, so `src/mounting.rs` contains a guess. If
the horizon moves the wrong way, the log tells you what to write there:

```text
INFO - up +0.02 -0.01 +0.99 g, turn +1 -2 +0 deg/s, lost 0
```

The three numbers after `up` belong to the sensor's x, y and z axis. Hold the board in three ways,
with right and top as you read the numbers on the screen. Each time one of them is close to +1 or
-1. Write that into the row, and 0 for the other two:

| Row | Point this at the ceiling |
|---|---|
| 1 | the right edge |
| 2 | the top edge |
| 3 | the screen |

The compiler refuses a table that no real sensor can have, such as one with a wrong sign.

If the writing stands on its side or upside down, set `ROTATION` in `src/screen.rs` first. It decides
which edge is the top.

## What you see

- Lying flat is level. Raise the top edge and there is more sky.
- `P` is how far the top edge is raised, and `R` is how far the right side is lowered.
- `R ---` means that the board stands nearly upright, where a roll means nothing.
- A red cross with `NO SENSOR` means that there was no attitude for half a second. The log says
  why.

## What it cannot do

- **Show where north is.** That needs a compass, which the board does not have.
- **Tell a steady push from tilt.** In a car that speeds up, the horizon is off until it stops doing
  that. Shaking does little.
- **Correct the accelerometer.** An error of 0.1 m/s² tilts the horizon by 0.6°. The gyroscope's
  offset is found by itself. A calibration mode is on the [roadmap](../../ROADMAP.md).

## Things to try

- `Noise` in `src/main.rs` sets how much each sensor is trusted. A larger `accel` makes the horizon
  calmer, and slower to correct itself.
- Everything runs on one of the two cores. Drawing blocks the sensor for some milliseconds per
  picture. The timestamps are right all the same, and `lost` in the log says if a reading got
  lost.
