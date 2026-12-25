# Safe shutdown

**Status: built, not yet run on hardware.** The code is in `surf::halt`. This page explains the
design and what it does not cover.

The goal: when something goes wrong, everything that can do harm is turned off, and we
know that it is.

> crabsurf is not a certified safety system. If people can get hurt, you need an
> independent way to cut the power that works without any software.

## Errors and faults are different things

- An **error** is a reading that failed or looks wrong. It is data. Send it through a wave
  as a `Result`, or let `Health` and the filter's gate deal with it. The pipeline goes on.
- A **fault** means that it is no longer safe to go on. It stops things, and stays until
  someone deals with it.

Some logic decides when errors add up to a fault. That is an ordinary decision, and
ordinary riders can make it.

## The core: a latch, not a channel

The first idea was to give each rider an optional error channel. The optional part is
right. A normal channel is not, because it can fail exactly when it matters:

| With a channel | With a latch |
|---|---|
| in a queue, only one rider gets the message | every rider sees it |
| can be full, so the sender has to wait | setting it never waits, even from an interrupt |
| a rider that starts late misses it | it stays set |
| a second fault can hide the first | the first fault is kept as the cause |

So there is a `Halt`: a flag that can be set once, from anywhere, and carries the cause.

```rust
static HALT: Halt<Fault, 3> = Halt::new(); // up to 3 riders

launch!(spawner, heat[heater: Heater] =
    Rider::new(DEMAND.rx(), Pass, heater).guarded_by(&HALT));

HALT.trip(Fault::TooHot);
```

The number is exact. If a guarded rider never starts, the system can never be confirmed as
safe.

Riders without `guarded_by` cost nothing extra and keep running. That is on purpose:
logging and telemetry should survive a fault.

## What a guarded rider does

1. It waits for the fault and for its normal work at the same time, and checks the fault
   first.
2. When the fault comes, it drops whatever it was doing. This includes waiting for input,
   waiting for room in a wave, and a write that never finishes.
3. It calls `make_safe` on its output.
4. It gives up its input, so that a wave does not wait for it and other riders go on.
5. It reports that it is safe, and never handles another item. It keeps holding the output,
   because dropping a pin can change its level.

The output says what safe means, because only it knows:

```rust
impl SafeState for Heater {
    async fn make_safe(&mut self) {
        self.pin.set_low();
    }
}
```

`guarded_by` accepts only outputs that implement this, so you cannot forget it. Waves do not
implement it: guard the rider that holds the actuator, not one that passes commands on.

Two warnings for whoever implements `make_safe`:

- A write may have been cut off halfway. `make_safe` has to work from any state, for
  instance by resetting the bus first.
- Off is not always safe. A pump that cools something hot may have to keep running.

## Who can trip it

| Source | How |
|---|---|
| any code, including interrupts | `HALT.trip(cause)` |
| any rider | `&HALT` is a `Sink`, so a decision can end in it |
| a silent sensor | `Timeout`, then a decision, then `&HALT` |
| readings that cannot be right | `Rider::watched`, with `ride_fn(decide).put_into(&HALT)` as the output for warnings. Without a queue in between, none can get lost. |
| a failing sensor | `Health`, then a decision, then `&HALT` |

## Four layers, because each one has a blind spot

Software cannot rescue software that hangs. The latch is the first of four layers:

| Layer | Catches | Blind spot |
|---|---|---|
| 1. `Halt` | faults that some rider notices | code that hangs and never gives up the processor |
| 2. Dead man's switch: an actuator turns off by itself without a fresh command | stuck riders upstream, lost messages | code that hangs, as above |
| 3. Hardware watchdog: resets the chip unless it is fed | hanging code, panics that loop | a chip that is broken |
| 4. Wiring: outputs are off unless driven, and an independent cutoff | everything above | |

- **Layer 2** is `.trip_if_idle(limit, cause)` on the guarded rider. If nothing reaches the output for
  that long, the latch trips. This covers silence, a sensor that sends only nonsense such as NaN, and
  a write that is stuck. Use it for anything that heats, moves or charges. The decision has to come
  regularly for this, also if nothing changes. `Threshold::repeating` does that.
- **Layer 3** is `HALT.supervise(..)`. Before each feeding it calls the roll, and every
  guarded rider has to answer. One that hangs or gets no processor time cannot. After a
  fault it goes on feeding only if every guarded rider has reported safe.
- **Layer 4** is up to the board. The docs should say so clearly: use pull resistors so that
  pins are in the safe state during reset.

A **panic** stops all riders at once, so the latch does not help. The panic handler has to
switch the pins off directly and then reset:

```rust
#[panic_handler]
fn panic(_: &core::panic::PanicInfo) -> ! {
    cortex_m::interrupt::disable();
    // Write to the port registers here. The drivers are out of reach.
    cortex_m::peripheral::SCB::sys_reset()
}
```

## Knowing that everything is off

`trip` only asks. Someone has to check, and that is the supervisor:

```rust
// Returns only if a rider did not become safe in time.
let not_safe = HALT
    .supervise(
        Duration::from_millis(100), // feed and call the roll this often
        Duration::from_millis(100), // time to become safe after a fault
        Fault::RiderStuck,
        || watchdog.feed(),
    )
    .await;
cortex_m::peripheral::SCB::sys_reset()
```

Set the hardware watchdog to more than both times together.

## How fast it is

A rider reacts the next time it gets the processor. So the reaction time is the longest
stretch that any rider on the same executor computes without waiting. If that is too
long, run the guarded riders on an Embassy interrupt executor with a higher priority.
Long computations belong into a `Background`, which makes that stretch short, see `surf::background`.
We should measure this on real chips.

## Decisions we made

1. **The system cannot start again without a reset.** A reset puts everything into a known
   state, including the pins. Restarting from half-finished work is where mistakes happen.
2. **Every rider reacts at once.** Industrial standards distinguish cutting power at once
   (stop category 0) from stopping under control and then cutting power (category 1). If two
   things need an order, such as heater first and pump a minute later, one output owns both
   and does it in its `make_safe`. Allow for that time in `supervise`.
3. **The time limit is optional.** It is recommended, but some actuators legitimately wait for
   hours.

## How it is tested

- A fault at every single moment of a run, including in the middle of a write and in the
  middle of `make_safe`. No command ever follows after the output is safe.
- Riders that are idle, stuck in a write, not started yet, missing or without processor time.
- Two faults in a row, a silent input, logic that takes too long, and a `make_safe` that hangs.
- Time limits, with the stress tester on a mock clock.

**On an emulated chip**, an interrupt that trips a `Halt` stops an actuator right away, see
`boards/emulated`.

**Not tested:** real chips and real reaction times. A HAL's driver may react
badly when a write is dropped halfway, so test that with yours.
