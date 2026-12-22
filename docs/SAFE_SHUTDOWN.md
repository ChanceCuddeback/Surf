# Safe shutdown

**Status: proposal.** Nothing here is built yet. The core was tried out in a prototype.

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

So we add a `Halt`: a flag that can be set once, from anywhere, and carries the cause.

```rust
static HALT: Halt<CriticalSectionRawMutex, Fault, 3> = Halt::new(); // up to 3 riders

launch!(spawner, heat = Rider::new(DEMAND.rx().unwrap(), Pass, heater).guarded_by(&HALT));

HALT.trip(Fault::TooHot);
```

Riders without `guarded_by` cost nothing extra and keep running. That is on purpose:
logging and telemetry should survive a fault.

## What a guarded rider does

1. It waits for the fault and for its normal work at the same time, and checks the fault
   first.
2. When the fault comes, it drops whatever it was doing. This includes waiting for input,
   waiting for room in a wave, and a write that never finishes.
3. It calls `make_safe` on its output.
4. It reports that it is safe, and never handles another item.

The output says what safe means, because only it knows:

```rust
impl SafeState for Heater {
    async fn make_safe(&mut self) {
        self.pin.set_low();
    }
}
```

`guarded_by` accepts only outputs that implement this, so you cannot forget it.

Two warnings for whoever implements `make_safe`:

- A write may have been cut off halfway. `make_safe` has to work from any state, for
  instance by resetting the bus first.
- Off is not always safe. A pump that cools something hot may have to keep running.

## Who can trip it

| Source | How |
|---|---|
| any code, including interrupts | `HALT.trip(cause)` |
| any rider | `&HALT` is a `Sink`, so a decision can end in it |
| a silent sensor | `Watchdog`, then a decision, then `&HALT` |
| a failing sensor | `Health`, then a decision, then `&HALT` |

## Four layers, because each one has a blind spot

Software cannot rescue software that hangs. The latch is the first of four layers:

| Layer | Catches | Blind spot |
|---|---|---|
| 1. `Halt` | faults that some rider notices | code that hangs and never gives up the processor |
| 2. Dead man's switch: an actuator turns off by itself without a fresh command | stuck riders upstream, lost messages | code that hangs, as above |
| 3. Hardware watchdog: resets the chip unless it is fed | hanging code, panics that loop | a chip that is broken |
| 4. Wiring: outputs are off unless driven, and an independent cutoff | everything above | |

- **Layer 2** is a limit on the guarded rider, such as `.within(200 ms)`. No input in time
  trips the latch. This should be the recommended default for anything that heats,
  moves or charges.
- **Layer 3** is fed by one supervisor rider. It feeds only while the latch is clear, or
  after every guarded rider has reported safe.
- **Layer 4** is up to the board. The docs should say so clearly: use pull resistors so that
  pins are in the safe state during reset.

A **panic** stops all riders at once, so the latch does not help. The panic handler has to
switch the pins off directly and then reset. We provide an example, since it depends on
the chip.

## Knowing that everything is off

`trip` only asks. The supervisor has to check:

```rust
match HALT.all_safe_within(Duration::from_millis(100)).await {
    Ok(()) => {}                       // everything reported safe
    Err(_) => cortex_m::peripheral::SCB::sys_reset(), // someone is stuck
}
```

## How fast it is

A rider reacts the next time it gets the processor. So the reaction time is the longest
stretch that any rider on the same executor computes without waiting. If that is too
long, run the guarded riders on an Embassy interrupt executor with a higher priority.
We should measure this on real chips.

## Decisions to make

1. **Can the system start again without a reset?**
   Proposal: no. A reset puts everything into a known state, including the pins. Restarting
   from half-finished work is where mistakes happen. We can add it later if needed.
2. **Is there an order for turning things off?**
   Industrial standards distinguish cutting power at once (stop category 0) from stopping
   under control and then cutting power (category 1).
   Proposal: every rider reacts at once. If two things need an order, such as heater first
   and pump a minute later, one output owns both and does it in its `make_safe`.
3. **Does a guarded rider need a time limit?**
   Proposal: optional in the code and recommended in the docs, because some actuators
   legitimately wait for hours.

## How we will test it

- Trip at every single step of a recording and check that no command reaches an actuator
  after `make_safe`.
- Trip while a rider is idle, blocked by a full wave, stuck in a write, and before it has
  started.
- Run the limits on a mock clock, together with the stress tester's gaps.

The prototype already covered: idle, stuck in a write, busy, started after the fault, and
two faults in a row.
