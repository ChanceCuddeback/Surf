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

It moves data, and that is all it does. Control and estimation are in
[Skeg](https://github.com/ChanceCuddeback/Skeg/tree/main/crates/skeg), and Surf runs any of it. Models and drivers of
particular sensors are up to your project.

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

The [rider guide](https://github.com/ChanceCuddeback/Surf/blob/main/docs/RIDERS.md) lists every
input, logic and output that comes with the library, and shows how to write your own.

## Launching on Embassy

Embassy tasks cannot be generic, so `launch!` writes the concrete task for you:

```rust,ignore
// Room for 8 samples and 2 receivers. If one of them is too slow, it misses the oldest.
static RAW: Broadcast<Sample<f32>, 8, 2> = Broadcast::new(Overflow::DropOldest);

launch!(spawner, acquire[adc: MyAdc] = Rider::new(
    Sampler::every(Duration::from_millis(10), adc),
    Pass,
    RAW.tx(),
));
launch!(spawner, filter = Rider::new(
    RAW.rx(),
    map(|volts| volts * 25.0).then(RollingMean::<f32, 8>::new()),
    SMOOTH.tx(),
));
```

A wave decides what happens when it is full: wait, or drop the newest or the oldest item. If you
launch more receivers than it has room for, it panics at the start and says which number to
raise.

See [`demo/`](https://github.com/ChanceCuddeback/Surf/tree/main/demo) for a full
fan controller that runs on your computer.

## Aligning sensors

Real sensors run at different rates, out of step and with jitter. `Align` turns
them into rows that all describe the same instant:

```rust,ignore
let align = Align::every(Duration::from_millis(10), (
    Averaged::new(GYRO.rx(), Duration::from_millis(3)),   // 1 kHz vector
    Point::new(ATTITUDE.rx(), Duration::from_millis(60)), // 20 Hz quaternion
));
launch!(spawner, control = Rider::new(align, MyController::new(), MOTORS.tx()));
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

### Sensors with their own clock

Many sensors stamp data with an internal counter that starts at a random time, runs
fast or slow, and drifts. `Synced` translates it to local time:

```rust,ignore
let spec = ClockSpec::new(40_000, 24, 10_000);       // 25 us ticks, 24 bits, 1%
launch!(spawner, sync = Rider::new(
    IMU.rx(),                                        // `Stamped` values
    Synced::new(spec, ms(0)..=ms(8), ms(2)),         // delay range, largest error
    IMU_LOCAL.tx(),                                  // ordinary `Sample`s
));
```

It keeps a guaranteed error bound, not an average: every timestamp is within the
stated error, or it is not emitted. That holds as long as the clock and the delays
stay within the limits you give it. The data alone is enough to sync, and a sync
pulse or a counter you can read makes it much tighter. It handles counter rollover,
and it starts over by itself when a sensor restarts.

## Fusing sensors

A Kalman filter combines noisy sensors into one estimate and says how sure it is.
[Skeg](https://github.com/ChanceCuddeback/Skeg/tree/main/crates/skeg) has one, and `control::Timed` tells it when each
reading was taken. You inject how the state moves and what each sensor measures:

```rust,ignore
// State: height in m and climb rate in m/s.
let motion = LinearMotion::constant_velocity(0.5);
let sensors = (
    ScalarSensor::new(RowVector2::new(1.0, 0.0), 0.8),   // barometer, 0.8 m noise
    ScalarSensor::new(RowVector2::new(0.0, 1.0), 0.1),   // climb rate, 0.1 m/s noise
);
let start = Estimate::new(Vector2::zeros(), Matrix2::identity() * 100.0);

launch!(spawner, fuse = Rider::new(
    InOrder::new(BARO.rx(), CLIMB.rx()),
    Timed::new(Kalman::new(motion, sensors, start).with_gate(4.0)), // ignore glitches
    STATE.tx(),                                          // read by several riders
));
```

- Each reading is used at its own timestamp. Rates may differ and jitter is fine.
- Feed it raw readings. Rows from `Align` would count a slow sensor's readings several
  times and make the filter overconfident.
- Time steps are solved exactly, so noise settings do not depend on sample rates.
- Timing errors count. If timestamps may be off, the uncertainty reflects it, and it does
  not shrink away by averaging.
- Every output reports how surprising the reading was, so you can check that your
  noise figures are right.
- Implement `Motion` or `SensorModel` yourself for nonlinear physics.

## Controlling something

`control::Timed` runs controllers in the same way, such as a PID, an LQR, an LQG or a planner (MPC):

```rust,ignore
let gains = Gains { proportional: 8.0, integral: 0.5, derivative: 0.0 };
let to_60 = map(|measured: f32| Tracking { target: 60.0, measured });

launch!(spawner, control = Rider::new(
    TEMPERATURE.rx(),
    to_60.then(Timed::new(Pid::new(gains, 0.0, 100.0))), // 0 to 100 % power
    POWER.tx(),
));
```

The division of labor: skeg does the math and has no clock. crabsurf has the timestamps, moves the
data, records it, and switches things off. See `surf::control`. Add `skeg` to your `Cargo.toml` with the same tag
that Surf uses, see [Using it](#using-it).

### When a computation takes long

A solver must not hold up a loop with a hard deadline, so they run apart. `Background` runs the solver in small
portions, up to a time limit, and publishes a plan. `Follow` turns the newest plan into a command for each
reading. It cannot be built without a fallback, for when the solver fails.

On an emulated chip, a loop inside of an interrupt gave all of its commands on time, 1000 per second, while the solver next
to it was slow, blocked the processor for 300 ms, got nonsense, or never finished. Each came within 39 µs. That is a
measurement and no proof, so measure yours with a `Meter`. See `surf::background`.

## Deciding when it is safe to decide

Each `Sample` states how far off its timestamp may be. Clock sync and slow reads fill
that in, and operators pass it on. An `Uncertain` value also knows its own standard
deviation, so a decision can wait until it is sure:

```rust,ignore
let height = map(|fused: Fused<f32, 2>| fused.estimate.element(0));
launch!(spawner, decide = Rider::new(
    STATE.rx(),
    height.then(Threshold::new(1.0, 2.0).when_sure(2.33)),  // 99%
    LANDING_GEAR.tx(),
));
```

## Noticing a bad sensor

Any rider can check what it puts out, and warn when something is out of bounds. Everything is
off until you switch it on:

```rust,ignore
const PRESSURE: Checks<f32, 64> = Checks::new()
    .range(0.0, 10.0)      // possible values
    .jump(2.0)             // between two readings
    .window::<64>()        // the checks below need one, of any size from 8 up
    .spread(0.01, 0.5)     // standard deviation: frozen or wild
    .shift(1.0)            // the median moved by this many noise levels
    .scale(2.5);           // the noise grew or shrank by this factor

launch!(spawner, acquire = Rider::new(pressure, Pass, RAW.tx())
    .watched("pressure", WARNINGS.tx(), PRESSURE));
```

You get one warning when a check begins to fail and one when it is over. They are samples in a
wave, so a rider can log or stream them. To turn everything off, put the decision next to the queue:
`(ride_fn(decide).put_into(&HALT), WARNINGS.tx())`. See `surf::watch` for which
check finds what, and for safe limits by window size.

With a filter there is an even better judge, because it knows what a sensor should read.
`Health` listens to the filter's output and reports when a sensor starts reading high
or low, scatters more than it should, or goes suspiciously quiet:

```rust,ignore
launch!(spawner, watch = Rider::new(
    STATE.rx(),
    Health::<f32, 2>::new(100, 4.0),  // 2 sensors, judged on every 100 readings of each
    ALARMS.tx(),
));
```

Two sensors that disagree show that something is wrong, but not which of them it is.

## Finding the breaking point

`stress` disturbs a recording more and more until your pipeline decides differently. It
runs on your computer, as part of `cargo test`:

```rust,ignore
let report = stress::margin(
    &decide(&recording),   // what it decides undisturbed
    (0..=100).step_by(10), // up to 100 ms of timestamp jitter
    100,                   // random tries at each level
    |ms, rng| {
        let mut disturbed = recording.clone();
        stress::jitter(&mut disturbed, Duration::from_millis(*ms), rng);
        decide(&disturbed)
    },
    |a, b| stress::same_events(a, b, Duration::from_millis(50)),
);
assert!(report.safe_up_to() >= Some(&40), "{report}");
```

It can also lose samples, cut gaps, freeze values, reorder, drift the clock, and add
noise, offsets and glitches. A margin is evidence from the runs that were made, not a
guarantee.

## Simulating a whole system

With the `sim` feature, riders control a simulated world, and the simulation has the clock. A minute passes in a
fraction of a second, and every run gives the same result, down to the last bit:

```rust,ignore
let sim = Sim::new(rig, Duration::from_millis(1)); // any `World`, such as a physics engine
let (encoders, motor, rig) = (Encoders(sim.clone()), Motor(sim.clone()), sim.clone());
let angle = sim.run(async move |spawner| {
    launch!(spawner, control[encoders: Encoders, motor: Motor] = Rider::new(
        Sampler::every(Duration::from_millis(10), encoders),
        my_controller(),
        motor,
    ));
    Timer::after_secs(60).await;
    rig.with(|rig| rig.angle)
});
```

Riders, timers and `launch!` are the same as on a chip. How long a chip computes is up to you to state, because a
simulation cannot know. See `surf::sim`, and `demo/simulated` for a pendulum that balances for a minute.

## Turning everything off

A `Halt` is a latch that any code can trip, including an interrupt. Guarded riders then drop
whatever they are doing, even a write that is stuck, and make their output safe:

```rust,ignore
static HALT: Halt<Fault, 1> = Halt::new(); // guards 1 rider

impl SafeState for Heater {
    async fn make_safe(&mut self) {
        self.pin.set_low();
    }
}

launch!(spawner, heat[heater: Heater] = Rider::new(DEMAND.rx(), Pass, heater)
    .guarded_by(&HALT)
    .trip_if_idle(Duration::from_millis(500), Fault::NoDemand)); // off if commands stop

HALT.trip(Fault::TooHot);
```

`HALT.supervise` feeds a hardware watchdog for as long as all guarded riders respond and,
after a fault, only if all of them have reported that they are safe.

This is not a certified safety system. Read
[docs/SAFE_SHUTDOWN.md](https://github.com/ChanceCuddeback/Surf/blob/main/docs/SAFE_SHUTDOWN.md)
before you rely on it.

## Replaying what went wrong

A `BlackBox` keeps the latest raw inputs in a fixed buffer. When something odd happens,
freeze it, save it to flash, and replay it on your computer through the same logic:

```rust,ignore
// On the device
static BLACK_BOX: BlackBox<16_384> = BlackBox::new(7);

launch!(spawner, filter = Rider::new(
    RAW.rx(),
    BLACK_BOX.record(0, 100, my_filter()), // a checkpoint every 100 items
    SMOOTH.tx(),
));

HALT.tripped().await;
BLACK_BOX.freeze();
shelf.save(BLACK_BOX.image().unwrap()).await?;

// On your computer
let recording = Recording::parse(&bytes)?;
let replayed = recording.replay::<Sample<f32>, _>(0, my_filter())?;
```

- The replay gives the same outputs as the device, bit for bit. Checkpoints of the logic's
  memory make that possible even though the buffer only holds the end.
- If your computer rounds differently from the chip, `replayed.mismatches` tells you.
- A power cut while saving never harms the recording before.

It needs the `black-box` feature, and `flash` for storage. Closures that capture variables
cannot be recorded, because they might have memory that nobody can see.

## Watching it live

Send what a rider emits to your computer, next to its real output:

```rust,ignore
static LINK: Link<8_192> = Link::new(7);

launch!(spawner, filter = Rider::new(
    RAW.rx(),
    my_filter(),
    (SMOOTH.tx(), LINK.tx("smooth")),
));
LINK.connect(usb_tx, usb_rx).await; // or a serial port, or a network socket
```

Then open it with the viewer in [`view/`](https://github.com/ChanceCuddeback/Surf/tree/main/view),
which is built on [Rerun](https://rerun.io). Channels describe their own types, so it works
with any firmware. Sending never holds up the device. It needs the `stream` feature.

Riders also run on a computer, such as the one inside of a robot. `surf::port` has the connections for that: TCP in both
directions, UDP and, with the `serial` feature, serial ports.

Laser scans show up as points in space. Every point keeps the time at which it was measured,
so walls stay straight although the robot moves during a scan. See `surf::lidar`, and
try it without hardware: `cd demo && cargo run --bin robot`.

Cameras work too: images travel in strips, wait for room instead of pushing out other data,
and appear in the viewer. See `surf::camera`, or run `cargo run --bin camera` in `demo`.

Some values hold until they change, such as whether a motor runs. The link repeats them, so that a
program that connects late knows them within a second:

```rust,ignore
static RUNS: State<bool> = State::new(false);

LINK.show("motor", &RUNS); // once, at the start
RUNS.set(true);            // from anywhere
```

It works in both directions. A computer can change settings and give commands, and a rider or a
function reacts to them:

```rust,ignore
static GAIN: Setting<f32> =
    Setting::new(0.5).checked(|gain| (0.0..=2.0).contains(gain));
static VALVE: Commands<Valve, Result<(), Jammed>> = Commands::new();

launch!(spawner, tune = Rider::new(LINK.rx("gain", &GAIN), Pass, CONTROLLER));
LINK.rx("valve", &VALVE).serve(async |valve| pins.turn(valve).await).await;
```

Define the messages once, in a crate that firmware and computer share, and the compiler checks
both sides:

```rust,ignore
surf::messages! {
    pub PUMP: Pump {
        temperature: Stream<f32>,
        runs: State<bool>,
        gain: Setting<f32>,
        valve: Command<Valve, Result<(), Jammed>>,
    }
}

LINK.rx(PUMP.valve, &VALVE);                                   // firmware
pump.send(PUMP.valve, &Valve::Close, limit)?;                  // computer
```

See [docs/SHARED_MESSAGES.md](https://github.com/ChanceCuddeback/Surf/blob/main/docs/SHARED_MESSAGES.md).

Your own program on the computer needs only a few lines:

```rust,ignore
let mut pump = Client::tcp("192.168.1.20:9870", &PUMP)?; // or `Client::connect(port::serial(path, baud)?, &PUMP)`
loop {
    pump.poll(|event| {
        if let Some(reading) = PUMP.temperature.read(event) {
            println!("{:.1} C", reading.value);
        }
    })?;
}
```

Type `gain 0.5` in the viewer's terminal to send it. A command is carried out at most once, and
the answer says whether it was, even if the connection drops data or the device restarts.

Compression is pluggable per channel. The built-in `Rice` codec is made for sensors: in a
simulation it shrank lidar scans to 43% and motion readings from 16 to 4.5 bytes, without
losing anything.

See [docs/STREAMING.md](https://github.com/ChanceCuddeback/Surf/blob/main/docs/STREAMING.md).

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
  `Timeout` to turn a silent sensor into an event.
- **Several inputs** as they arrive through `Merge`, sorted by timestamp through
  `InOrder`, or on one timeline through `Align`.
- **Clock sync** with a hard error bound through `Synced`.
- **Filters and controllers** of [Skeg](https://github.com/ChanceCuddeback/Skeg/tree/main/crates/skeg) as riders, through
  `Timed`: Kalman filters, PID, LQR, planners and more.
- **Checks on every rider** through `watched`: range, jumps, intervals, spread, median shift and
  more, each one only if you want it.
- **Messages to the device** through `Setting` and `Commands`.
- **Camera images** in strips through `camera`: gray, color or JPEG.
- **Laser scanners** in 2D and 3D through `lidar`. The viewer corrects them for the motion of the robot.
- **Uncertainty** in time and value that travels with the data.
- **Slow computations** through `Background` and `Follow`, next to a loop that must never be late, and a
  `Meter` that shows how late it ever was.
- **Counters** for every reading that a filter, an alignment or a clock sync has to drop.
- **Operators:** `RollingMean`, `RollingStats`, `LowPass`, `Latency`, `Rate`,
  `Decimate`, `map`, `Threshold` with hysteresis or a confidence level, and `Windowed` for your own math over
  history.
- **Safe shutdown** through `Halt`, with time limits and supervision.
- **Live streaming** to a viewer, over any connection.
- **Connections** for programs on a computer through `port`: TCP, UDP and serial ports.
- **Black box:** record the last moments on the device and replay them exactly.
- **Replay:** run a whole lineup against recorded data on your computer, and `stress` to
  find out how much trouble it can take.
- **Simulation:** run it against a simulated world through `sim`, faster than real time.

## Good to know

- A `Broadcast` receiver sees only what is sent after it was created. Embassy does
  not promise which task starts first, so do not rely on the very first sample.
- A sink that blocks delays only its own rider. Give slow storage its own rider
  and a wave deep enough to cover the stall.
- `Synced` uses `f64`, which most microcontrollers compute in software. It has not been measured on real
  chips yet.
- Operators need `f32` or `f64`. Fixed-point is not supported yet.

## Roadmap

See [ROADMAP.md](https://github.com/ChanceCuddeback/Surf/blob/main/ROADMAP.md) for what
comes next and why.

## Using it

The package is `crabsurf`, and you import it as `surf`:

```toml
[dependencies]
crabsurf = { git = "https://github.com/ChanceCuddeback/Surf", tag = "v0.1.0" }
# Only for controllers and filters. It has to be this tag, or Surf does not recognize them.
skeg = { git = "https://github.com/ChanceCuddeback/Skeg", tag = "v0.1.0" }
```

## Developing

```sh
cargo test --features std,flash,heatshrink,serial,sim
cd demo && cargo run
```

The conventions are in [AGENTS.md](AGENTS.md) and [docs/RUST_RULES.md](docs/RUST_RULES.md).

New work goes to the `dev` branch through pull requests. `main` only gets what has proven
itself on `dev`. Both need passing checks.

## Examples

These run on a computer without any hardware, in the `demo` folder:

| Example | Start | Listen |
|---|---|---|
| a force sensor, the smallest one | `cargo run --bin force-sensor` | `cargo run --bin force-subscriber` |
| a fan controller that can be controlled | `cargo run` | `cargo run --bin subscriber`, or `plotter` |
| a robot with a laser scanner | `cargo run --bin robot` | the viewer in `view` |
| a camera | `cargo run --bin camera` | the viewer in `view` |
| a pendulum that balances on a cart | `cargo run --bin cartpole` | it draws itself |
| the same pendulum in simulated time | `cargo run -p simulated` | it prints a table |
| an artificial horizon | `cargo run --bin horizon` | look at `horizon.png` and `calibration.png` |

The horizon also has firmware for a real board with a motion sensor and a round screen, the
[Waveshare ESP32-S3-LCD-1.28](boards/esp32-s3-lcd-1.28/README.md).

Without a board, [an emulated Cortex-M4F](boards/emulated/README.md) runs riders, and shows how many
instructions and bytes they take.

## License

Use it freely, including in commercial and closed-source products, under either
the [MIT license](LICENSE-MIT) or the [Apache License 2.0](LICENSE-APACHE), at your
option.

Unless you state otherwise, any contribution you intentionally submit for
inclusion in this work, as defined in the Apache-2.0 license, is dual licensed as
above, without additional terms.
