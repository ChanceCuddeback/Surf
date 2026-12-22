# crabsurf

Ride your data waves. 🦀🌊

Event-driven time series pipelines for microcontrollers, built on
[Embassy](https://embassy.dev). `no_std`, no heap, no `unsafe`.

Most sensor firmware does the same four things: acquire, compute, decide, store.
crabsurf keeps them apart. Each one is a **rider**, and riders only meet through
**waves**, so you can change, test or replace one without touching the others.

```text
            RAW wave              SMOOTH wave
 acquire ─────────────▶ filter ─┬─────────────▶ decide ──▶ fan
                                └─────────────▶ store  ──▶ flash
```

> **Status:** early. The API will change, and it has not run on real hardware yet.

## A rider is three injected parts

```rust
use embassy_time::Instant;
use surf::{Rider, Sample, ops::Threshold, replay::{Collect, Replay}};

let recording = [20.0, 26.0, 31.0].map(|c| Sample::new(Instant::from_millis(0), c));
let mut events: Vec<_> = Vec::new();

let rider = Rider::new(
    Replay::new(recording),      // input:  any `Source`
    Threshold::new(24.0, 30.0),  // logic:  any `Ride`
    Collect(&mut events),        // output: any `Sink`
);
```

On the device, the input is a sensor and the output is a pin. In a test, they are
a recording and a `Vec`. The logic is identical. Injection uses generics, so it is
resolved at compile time.

`Ride` is plain synchronous code that never touches a clock. Time arrives inside
each `Sample`, stamped at acquisition.

## Launching on Embassy

Embassy tasks cannot be generic, so `launch!` writes the concrete task for you:

```rust,ignore
static RAW: Broadcast<CriticalSectionRawMutex, Sample<f32>, 8, 2> = Broadcast::new();

launch!(spawner, acquire[adc: MyAdc] = Rider::new(
    Sampler::every(Duration::from_millis(10), adc),
    Pass,
    RAW.tx(Overflow::DropOldest).unwrap(),
));
```

See [`demo/`](https://github.com/ChanceCuddeback/Surf/tree/main/demo) for a full
fan controller that runs on your computer.

## Aligning sensors

Real sensors run at different rates, out of step and with jitter. `Align` turns
them into rows that all describe the same instant:

```rust,ignore
let align = Align::every(Duration::from_millis(10), (
    Averaged::new(GYRO.rx().unwrap(), Duration::from_millis(3)),   // 1 kHz vector
    Point::new(ATTITUDE.rx().unwrap(), Duration::from_millis(60)), // 20 Hz quaternion
));
launch!(spawner, fuse = Rider::new(align, MyEstimator::new(), STATE.tx()));
```

It aims to be physically honest:

- It interpolates and never extrapolates, so rows wait for the slowest sensor.
- It never bridges a gap longer than the limit you set. A dropout is a hole.
- The type picks the math: straight lines for temperatures and vectors, the short
  way round for `Angle`, constant angular velocity for `UnitQuaternion`, and no
  blending for a `Held` switch.
- `Averaged` conserves the integral and suppresses the aliasing you would get by
  picking points from a fast signal. Averaging an angle does not compile.
- `Latency` and `RollingMean::centered` correct timestamps for sensor and filter
  delay, which would otherwise look like a real difference between sensors.

The `align` module docs give the error bounds and what it needs from you.

Vectors, matrices and rotations come from [`nalgebra`](https://nalgebra.rs),
re-exported as `surf::nalgebra`. Turn off default features to leave it out.

## Vocabulary

| Term | Meaning |
|---|---|
| `Rider` | a node: input, logic, output |
| `wave` | a channel between riders: `Broadcast`, `Latest` or `Queue` (MPMC) |
| `Wake` | the history a rider leaves behind: its last `N` samples |
| lineup | all the riders you launch together |

## What is in the box

- **Waves** with an explicit `Overflow` policy (`Block`, `DropNewest`,
  `DropOldest`) and a count of what was lost.
- **Timing events:** `Sampler` for periodic reads, `Ticks` for periodic work, and
  `Watchdog` to turn a silent sensor into an event.
- **Several inputs** as they arrive through `Merge`, or on one timeline through
  `Align`.
- **Operators:** `RollingMean`, `RollingStats`, `LowPass`, `Latency`, `Rate`,
  `Decimate`, `Threshold` with hysteresis, and `Windowed` for your own math over
  history.
- **Replay:** run a whole lineup against recorded data on your computer.

## Good to know

- A `Broadcast` receiver sees only what is sent after it was created. Embassy does
  not promise which task starts first, so do not rely on the very first sample.
- A sink that blocks delays only its own rider. Give slow storage its own rider
  and a wave deep enough to cover the stall.
- All timestamps must come from one clock. Nothing corrects for clock drift yet.
- Operators need `f32` or `f64`. Fixed-point is not supported yet.

## Roadmap

1. Clock synchronization, for sensors and chips that keep their own time
2. Fusion: a Kalman filter that weighs aligned sensors by their noise
3. Buffered storage sinks for flash
4. Fixed-point operators

## Using it

The package is `crabsurf`, and you import it as `surf`:

```toml
[dependencies]
crabsurf = { git = "https://github.com/ChanceCuddeback/Surf" }
```

## Developing

```sh
cargo test --features std
cd demo && cargo run
```

## License

Use it freely, including in commercial and closed-source products, under either
the [MIT license](LICENSE-MIT) or the [Apache License 2.0](LICENSE-APACHE), at your
option.

Unless you state otherwise, any contribution you intentionally submit for
inclusion in this work, as defined in the Apache-2.0 license, is dual licensed as
above, without additional terms.
