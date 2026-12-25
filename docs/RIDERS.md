# What you can plug into a rider

A rider has three slots. You choose what goes into each one, and the rider never knows where its
data comes from or where it goes. That is why the same logic runs on a chip, in a test and in a
replay.

```text
Rider::new( input  ,  logic  ,  output )
            Source    Ride      Sink
            waits     decides   delivers
```

For every item that the input yields, the logic is called once. If it returns `Some`, the output
gets that. Then the rider waits for the next item.

**Contents:** [Example](#example) · [Write your own](#write-your-own) · [Inputs](#inputs) ·
[Logic](#logic) · [Outputs](#outputs) · [Losses](#nothing-gets-lost-in-silence) ·
[Around a rider](#around-a-rider) · [Slow computations](#slow-computations) · [Tests](#tests) ·
[Rules](#rules)

## Example

```rust,no_run
use embassy_executor::Spawner;
use embassy_time::Duration;
use surf::{ops::RollingMean, prelude::*, time::{Sampler, Sensor}};

static RAW: Broadcast<Sample<f32>, 8, 1> = Broadcast::new(Overflow::DropOldest);

struct Thermometer;

impl Sensor for Thermometer {
    type Value = f32;

    async fn read(&mut self) -> f32 {
        21.5 // ask your hardware here
    }
}

struct Display;

impl Sink<Sample<f32>> for Display {
    async fn put(&mut self, temperature: Sample<f32>) {
        println!("{:.1} C", temperature.value);
    }
}

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    launch!(spawner, acquire = Rider::new(
        Sampler::every(Duration::from_millis(100), Thermometer),
        Pass,
        RAW.tx(),
    ));
    launch!(spawner, show = Rider::new(
        RAW.rx(),
        RollingMean::<f32, 8>::new().then(map(|celsius: f32| celsius * 1.8 + 32.0)),
        Display,
    ));
}
```

`launch!` builds the rider inside of its task, so it can use statics. Name local variables with
their types to move them in: `launch!(spawner, acquire[adc: MyAdc] = Rider::new(…))`.

## Write your own

There is one trait for each slot, with one method each.

| Trait | Method | Waits | Use it for |
|---|---|---|---|
| `Sensor` | `async fn read(&mut self) -> Value` | yes | hardware that you ask for a reading. `Sampler` makes it an input. |
| `Source` | `async fn next(&mut self) -> Item` | yes | anything that yields items by itself, such as an interrupt |
| `Ride<In>` | `fn ride(&mut self, input: In) -> Option<Out>` | never | filters and decisions |
| `Sink<T>` | `async fn put(&mut self, item: T)` | yes | motors, displays, storage |
| `SafeState` | `async fn make_safe(&mut self)` | yes | an output that must be switched off after a fault |

```rust
use surf::{Ride, Sample, Sink, Source};

/// A button that an interrupt reports.
struct Button;

impl Source for Button {
    type Item = bool;

    async fn next(&mut self) -> bool {
        true // wait for the pin here
    }
}

/// Counts how often it was pressed. Memory between two items lives in the type.
struct Counter {
    presses: u32,
}

impl Ride<bool> for Counter {
    type Out = u32;

    fn ride(&mut self, pressed: bool) -> Option<u32> {
        self.presses += u32::from(pressed);
        pressed.then_some(self.presses)
    }
}

/// Shows a number.
struct Digits;

impl Sink<u32> for Digits {
    async fn put(&mut self, number: u32) {
        println!("{number}");
    }
}
```

For logic without a type of its own, use a closure: `map` or `ride_fn`, see [Logic](#logic).

## Inputs

Anything with `Source`.

### From other riders

A wave stands between riders. It is a `static`, and `rx()` makes a receiver.

| Input | What it yields | How it works |
|---|---|---|
| `Broadcast` | every item, to every receiver | Keeps the last items in a ring. Every receiver has its own place in it. |
| `Latest` | the newest item, to every receiver | Keeps one item. Those in between are skipped. The first item is the current one, if there is one. |
| `Queue` | each item, to one receiver | First in, first out. Several riders can share the work. |

If a wave is full, `Overflow` decides: `Block` waits, `DropNewest` and `DropOldest` lose something
and count it.

### From hardware and time

| Input | What it yields | How it works |
|---|---|---|
| `Sampler::every(period, sensor)` | `Sample<Value>` | Reads a `Sensor` once per period. The timestamp is the middle of the read, and half its duration is the possible error. |
| `Ticks::every(period)` | `Instant` | The time, once per period. For work that has to be done regularly. |

### From a computer

`LINK.rx(name, &STATIC)` opens the input and gives back the source.

| Input | What it yields | How it works |
|---|---|---|
| `&Setting<T>` | `Sample<T>`, the newest value | Only what a computer has sent, and not the default. If two arrive, the newer one counts. |
| `&Commands<T, R>` | `Sample<Order<T, R>>`, each one once | In order. `order.value.answer(…)` tells the computer how it went. |

### From a fault

| Input | What it yields | How it works |
|---|---|---|
| `&Halt<F>` | `Sample<F>`, once | Waits until the `Halt` is tripped and yields the cause. For a rider that reports it. |

### Several at once

These take other inputs and are inputs themselves, so you can nest them.

| Input | What it yields | How it works |
|---|---|---|
| `Merge::new(a, b)` | `Either<A, B>` | Whatever comes first. If both are ready, they take turns. |
| `InOrder::new(a, b)` | `Sample<Either<A, B>>` | Sorted by timestamp. Holds an item back until the other input is past it. `with_patience` limits that. |
| `Align::every(period, tracks)` | `Sample` of a tuple | All tracks at the same instants. `Point` interpolates between samples, and `Averaged` takes the mean of the period. |
| `Timeout::new(input, limit)` | `Heard<T>` | `Heard::Item`, or `Heard::Silent` if nothing came for `limit`. It turns a dead sensor into something that logic can react to. |

`Merge`, `InOrder` and `Timeout` give up waiting for an input when something else happens first.
An input must not lose anything then. All of the above are fine with that, except for `Sampler`: a
read would stop halfway. Give it a rider of its own.

### From a recording

| Input | What it yields | How it works |
|---|---|---|
| `Replay::new(items)` | the items | One after the other, as fast as the rider takes them. |
| `OnTime::new(samples)` | the samples | At the time in their timestamps, by the clock. For logic that depends on silence. |

## Logic

Anything with `Ride<In>`. It never waits and cannot look at a clock. The time is in the sample.

### General

| Logic | Takes → gives | How it works |
|---|---|---|
| `Pass` | `T` → `T` | Forwards everything. For riders that only connect two things. |
| `map(f)` | `Sample<T>` → `Sample<U>` | Changes the value and keeps the timestamp. |
| `ride_fn(f)` | `T` → `Option<U>` | Any closure. `None` lets nothing through. |
| `a.then(b)` | what `a` takes → what `b` gives | Two in a row, without a wave and without a second task. |

```rust
use surf::{Ride, RideExt, Sample, ops::map, ride_fn};

// Volts to newtons, and only what is above 10.
let mut logic = map(|volts: f32| volts * 8.0)
    .then(ride_fn(|force: Sample<f32>| (force.value > 10.0).then_some(force)));

let at = embassy_time::Instant::from_millis(3);
assert_eq!(logic.ride(Sample::new(at, 1.0)), None);
assert_eq!(logic.ride(Sample::new(at, 2.0)), Some(Sample::new(at, 16.0)));
```

### Signals (`surf::ops`)

| Logic | Takes → gives | How it works |
|---|---|---|
| `LowPass::new(tau)` | `Sample<T>` → `Sample<T>` | Smooths. Uses the real time between samples, so gaps do no harm. |
| `RollingMean::<T, N>::new()` | `Sample<T>` → `Sample<T>` | Mean of the last `N`. `centered()` stamps it with the middle of the window. |
| `RollingStats::<T, N>::new()` | `Sample<T>` → `Sample<Stats<T>>` | Mean, variance, smallest and largest of the last `N`. |
| `Windowed::new(f)` | `Sample<T>` → what `f` returns | Your closure, with the last `N` samples. |
| `Rate::new()` | `Sample<T>` → `Sample<T>` | Change per second. |
| `Decimate::new(n)` | `T` → `T` | Every `n`th item. |
| `Threshold::new(low, high)` | `Sample<T>` → `Sample<Crossing>` | An event when the value crosses a limit, with hysteresis. `when_sure` waits until noise cannot be the reason. `repeating` answers every reading, also if nothing changed. |
| `WithSigma::new(sigma)` | `Sample<T>` → `Sample<Uncertain<T>>` | Adds how much the sensor scatters. |
| `Latency::new(delay)` | `Sample<T>` → `Sample<T>` | Corrects the timestamp of a sensor that always answers late. |

### Clocks

| Logic | Takes → gives | How it works |
|---|---|---|
| `clock::Synced` | `Stamped<T>` → `Sample<T>` | Translates timestamps of another clock into ours, with a limit for the error. |

### Control and estimation

Surf has none, but it runs what [skeg](https://github.com/ChanceCuddeback/Skeg/tree/main/crates/skeg) has.

| Logic | Takes → gives | How it works |
|---|---|---|
| `control::Timed::new(controller)` | what the controller measures → `Sample` of its command or estimate | Runs any `Controller`, such as `Pid`, `StateFeedback` (LQR), `Kalman`, `Mhe` or `Mpc`, and tells it how much time has passed. Nothing comes out for a reading that makes no sense, so use `trip_if_idle` on the actuator. |
| `background::Follow::new(fallback)` | `Either` of a state and a policy → `Sample` of a command | Does what the newest policy says, such as a plan with feedback that a solver has made in the background. Without a policy that still counts, it uses the fallback, and `count_fallbacks` counts that. |

If a computation takes too long for the loop that needs it, see [Slow computations](#slow-computations).

### Preparing data for a link

| Logic | Takes → gives | How it works |
|---|---|---|
| `pack::Batcher` | `Sample<T>` → `Sample<Batch<T, N>>` | Collects `N` readings, which compress far better than single ones. |
| `pack::Quantize` | floats → integers | Rounds to steps that you choose, because noise cannot be compressed. |

Logic for one kind of sensor is in the demos, to copy from: `demo/motion` for motion sensors (which way is up, and
a calibration by hand, with the math of [Trimline](https://github.com/ChanceCuddeback/Trimline)) and `demo/robot`
for laser scanners.

### Recording

`BLACK_BOX.record(channel, every, logic)` (`Recorded`) wraps any of the above. It writes down each
input, and the memory of the logic from time to time, so that you can run the same data through
it later.

## Outputs

Anything with `Sink<T>`.

| Output | What it takes | How it works |
|---|---|---|
| `WAVE.tx()` | `T` | Hands items to other riders. Works for `Broadcast`, `Latest` and `Queue`. |
| `LINK.tx(name)` (`LinkTx`) | `Sample<T>` | Streams to a computer. Never waits: if the connection is too slow, the oldest data is lost and counted. `.with(codec)` compresses. |
| `&State<T>` | `Sample<T>` | Something that holds until it changes. `LINK.show` repeats it for computers that connect late. |
| `&Halt<F>` | `F` or `Sample<F>` | Trips it. All guarded riders become safe. |
| `BLACK_BOX.tx(channel)` (`BlackBoxTx`) | `T` | Writes it into the black box. |
| `METER.on(output)` (`Metered`) | `Sample<T>` | Notes how long it took from the timestamp until `output` had the sample, and counts those over a limit. `METER.timing()` has the longest delay and the longest gap so far. |
| `Collect(&mut list)` | `T` | Adds it to a list. For tests. |
| `logic.put_into(output)` (`PutInto`) | what the logic takes | Puts logic in front of an output, without a wave in between. For a decision that must not get lost, such as `ride_fn(decide).put_into(&HALT)`. |
| `(a, b)` | what both take | Delivers to `a` and then to `b`. Nest them for more: `(a, (b, c))`. |

A slow output only holds up its own rider.

## Nothing gets lost in silence

| What | Where to look |
|---|---|
| a wave was full | `WAVE.lost()` |
| a link was too slow | the viewer and `Receiver` report it for each channel |
| a program that listens was too slow for `Port::listen`, or a connection broke | a `Counter`, with `Port::count_lost` |
| a reading was late, or useless in another way | a `Counter` that you hand over |
| a computation had to stop early | a `Counter`, with `Background::count_out_of_time` |
| nobody had a plan, so the fallback had to do | a `Counter`, with `Follow::count_fallbacks` |
| a command came too late | `METER.timing().late` |

`Timed`, `Background`, `Synced`, `InOrder`, `Point` and `Averaged` have to drop readings that come
late, and some others that they cannot use. Give them a counter, and any rider can see how many:

```rust
use surf::{Counter, InOrder, prelude::*};

static ONE: Broadcast<Sample<f32>, 8, 1> = Broadcast::new(Overflow::DropOldest);
static OTHER: Broadcast<Sample<f32>, 8, 1> = Broadcast::new(Overflow::DropOldest);
static DROPPED: Counter = Counter::new();

let both = InOrder::new(ONE.rx(), OTHER.rx()).count_dropped(&DROPPED);
// Later, in any rider:
if DROPPED.get() > 0 {
    println!("{} readings were of no use", DROPPED.get());
}
```

A `Threshold` or a window that gives no output has lost nothing: it has nothing to say yet.

## Around a rider

| Method | What it adds |
|---|---|
| `.watched(name, warnings, CHECKS)` | Checks everything that the rider puts out, and sends a `Warning` to another output if something is wrong. All checks are off until you turn them on. |
| `.guarded_by(&HALT)` | If the `Halt` is tripped, the rider stops for good and calls `make_safe` on its output. The output needs `SafeState`. |
| `.trip_if_idle(limit, cause)` | Trips the `Halt` if nothing reaches the output for longer than `limit`, whatever the reason. Starts with the first delivery. The logic has to answer regularly, so make a `Threshold` `repeating()`. Only for guarded riders. |

They go in this order:

```rust,no_run
use embassy_time::Duration;
use surf::{
    halt::{Halt, SafeState}, prelude::*, watch::{Checks, Warning},
};

static DEMAND: Latest<Sample<f32>, 1> = Latest::new();
static WARNINGS: Queue<Sample<Warning>, 8> = Queue::new(Overflow::DropOldest);
static HALT: Halt<Fault, 1> = Halt::new();

const POWER: Checks<f32> = Checks::new().range(0.0, 1.0).jump(0.5);

#[derive(Clone)]
enum Fault {
    NoDemand,
}

struct Heater;

impl Sink<Sample<f32>> for Heater {
    async fn put(&mut self, power: Sample<f32>) {
        println!("heating with {}", power.value);
    }
}

impl SafeState for Heater {
    async fn make_safe(&mut self) {
        println!("off");
    }
}

fn start(spawner: embassy_executor::Spawner) {
    launch!(spawner, heat = Rider::new(DEMAND.rx(), Pass, Heater)
        .watched("heater", WARNINGS.tx(), POWER)
        .guarded_by(&HALT)
        .trip_if_idle(Duration::from_millis(500), Fault::NoDemand));
}
```

## Slow computations

Logic computes its answer at once, and nothing else on the same executor happens meanwhile. For a solver that
takes 100 ms, that is too long. `background::Background` is a rider for that:

```rust,ignore
launch!(spawner, plan = Background::new(
    STATE.rx(),                // a `Latest`, so it always starts with the newest one
    mpc,                       // anything from skeg that is `Anytime`
    |mpc, _| Some(mpc.plan()), // what the others get
    PLAN.tx(),
).stop_after(Duration::from_millis(80)));
```

It works in small portions and lets others have a turn in between. When time is up, it takes the best answer so
far. A `Follow` in a fast rider turns the newest plan into commands. If a deadline is hard, run that rider
in an interrupt or on an interrupt executor. `surf::background` explains the choices and what can still
go wrong.

## Tests

Swap the input and the output, and keep the logic. No hardware and no waiting:

```rust
use std::pin::pin;

use embassy_time::Instant;
use surf::{Rider, Sample, ops::{Crossing, Threshold}, replay::{Collect, Replay, run_until_stalled}};

let sample = |ms, value| Sample::new(Instant::from_millis(ms), value);
let recorded = [sample(0, 20.0), sample(10, 26.0), sample(20, 31.0), sample(30, 24.0)];

let mut events = vec![];
let rider = Rider::new(
    Replay::new(recorded),
    Threshold::new(25.0, 30.0),
    Collect(&mut events),
);
let _ = run_until_stalled(pin!(rider.run()));

let events: Vec<_> = events.iter().map(|event| event.value).collect();
assert_eq!(events, [Crossing::Falling, Crossing::Rising, Crossing::Falling]);
```

Logic is an ordinary function, so `logic.ride(sample)` works too.

If the output changes what the input measures, a recording is not enough. With the `sim` feature, riders
run in a simulated world whose clock belongs to the simulation:

```rust,ignore
let sim = Sim::new(tank, Duration::from_millis(1));           // anything that is a `World`
let (gauge, pump) = (Gauge(sim.clone()), Pump(sim.clone())); // a `Sensor` and a `Sink`
sim.run(async move |spawner| {
    launch!(spawner, fill[gauge: Gauge, pump: Pump] = Rider::new(
        Sampler::every(Duration::from_millis(100), gauge), logic(), pump));
    Timer::after_secs(60).await;                              // takes a moment
});
```

The sensor and the sink look like those for hardware: `self.0.with(|tank| tank.water)` reads the world, and
`self.0.with(|tank| tank.inflow = flow)` changes it. `Timer::after(delay).await` in front of that
stands for the time that a chip computes. `surf::sim` has the whole example.

## Rules

- **Logic does not touch hardware or clocks.** Then a recording gives the same result every time.
- **Memory belongs into the type that has `Ride`.** Closures that capture something work, but the
  black box refuses them, because it cannot save what they remember.
- **Errors are values.** Let a sensor yield a `Result` and decide in the next rider.
- **One rider or two?** Use `then` if both parts always run at the same rate. Use a wave if somebody
  else needs the result as well, or if one part is slow. If it computes for long, make it a `Background`.
- **Only guard the rider that holds the actuator.** Waves do not have `SafeState`, because making a
  wave safe would leave the motor running.
