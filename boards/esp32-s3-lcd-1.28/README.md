# An artificial horizon on the Waveshare ESP32-S3-LCD-1.28

The board has a motion sensor and a round screen. This program shows how the board is held, like
the instrument in an airplane.

```text
sensor -> RAW -> compensate -> COMPENSATED -> attitude filter -> ATTITUDE -> screen
           |         ^
           |         +---- CALIBRATION, also kept in flash
           v                    ^
button -> calibrator -----------+
```

> **Status:** it compiles, and CI checks that. It has never run on a real board. The filter and the
> drawing are tested on a computer.

## See it without the board

```sh
cd demo
cargo run --bin horizon
```

This moves a simulated board and writes what the screen would show to `demo/horizon.png` and
`demo/calibration.png`.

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

If the screen stays dark, look at the log. `screen:` with an error means that the pictures do not get
to the screen, and that the pins are not the reason. Without such a line, try the other version of the
board.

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

## Calibrate it

Cheap sensors can show a tilt of several degrees on a level table. To correct that:

1. Let the board run for a few minutes, so that it is warm.
2. Press **BOOT**. The screen shows what is missing.
3. Hold each side up once, in any order: the screen, the back and the four edges. An arrow stands
   for the edge that has to point at the ceiling. The angle may be up to 30 degrees off, but hold
   the board still for more than a second, so rest it on something. For the back, turn the board
   over, wait two seconds, and look again.
4. `CALIBRATED` shows the largest offsets that were found. From then on the horizon uses them, also
   after the power was off.

It gives up after a minute without a new side, and then the calibration from before stays. Press BOOT
again to start over.

In simulations, a typical cheap sensor is less than 1.4° off after this, and less than 1.2° with 12
positions. For those, change `Calibrator::new()` in `src/main.rs` to
`Calibrator::new().with_poses(12)`, and also hold the board at angles in between. That also reveals a
bad measurement, which six positions cannot do.

The calibration is in the first 4 kB of the flash partition `nvs`. To forget it, run
`espflash erase-region 0x9000 0x1000`. That is where `espflash` puts this partition.

If the arrows light up at the wrong edge, the mounting is not right yet. The calibration is good all
the same, since it does not depend on that.

## What you see

- Lying flat is level. Raise the top edge and there is more sky.
- `P` is how far the top edge is raised, and `R` is how far the right side is lowered.
- `R ---` means that the board stands nearly upright, where a roll means nothing.
- A red cross with `NO SENSOR` means that there was no attitude for half a second. The log says
  why.

## What it cannot do

- **Show where north is.** That needs a compass, which the board does not have.
- **Tell a steady push from tilt.** In a car that speeds up, the horizon slowly goes wrong, and it is
  off by several degrees in a long curve.
- **Be exact while you wave it around.** Expect a degree or two. It is best if the board lies still
  for a second after it was switched on, because that is when the filter learns how far off the
  gyroscope is.
- **Know how the sensor is tilted in its case.** After a calibration, level means level for the
  sensor. If it is soldered on at a slight angle, that remains.

## Things to try

- `Noise` in `src/main.rs` sets how much each sensor is trusted. A larger `accel` makes the horizon
  calmer, and slower to correct itself. `arm` is how far the board is from the joint around which
  you turn it.
- Everything runs on one of the two cores. Drawing blocks the sensor for some milliseconds per
  picture. The timestamps are right all the same, and `lost` in the log says if a reading got
  lost.
