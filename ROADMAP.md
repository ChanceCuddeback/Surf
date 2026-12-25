# Roadmap

What we want to add next, in which order, and how we will know that it works.

## The idea

Every decision should know how old its data is and how certain it is. Plenty of
libraries move samples around or offer a Kalman filter. crabsurf should be the one you
use when a wrong or late reading must not lead to a wrong action.

Rules that apply to every step:

- **Claims are bounds or tested statistics.** If the library says 99%, a simulation with
  a known truth has to show 99%.
- **Pay for what you use.** No heap, no `unsafe`, and no cost for features left out.
- **Everything runs on a host.** Hardware is for measuring, not for finding out whether
  the logic is right.

## Where we are

Done: riders, waves, timing events, history, operators, replay, alignment, clock sync, a
Kalman filter, and steps 1 to 5 below. Everything builds for four chip families in CI, and runs on an emulated
one. Nothing has run on real hardware yet.

## Step 1: uncertainty that travels with the data (done)

**Problem.** `Synced` knows how far off each timestamp can be and then throws that away. The
filter assumes perfect timestamps. Decisions compare a bare number with a limit.

**What we add**

- Every `Sample` carries a `TimeError`: how far off its timestamp can be. Sources fill
  it in and operators pass it on.
- `Uncertain<T>`: a value with its standard deviation.
- The filter turns timing errors into state uncertainty. It treats them as an offset that
  stays the same between readings, because that is what clock and latency errors do.
  Averaging many readings must not make such an error disappear.
- `Threshold::when_sure`: act only if the value is past the limit with a chosen
  confidence.

**Done when**

- A `Sample<f32>` takes no more memory than before.
- In simulations with a hidden constant timing offset, real errors match the claimed
  covariance.
- Wrong decisions near a limit occur no more often than the chosen confidence allows.

## Step 2: sensor health (done)

It comes right after step 1 because it judges readings
against their claimed uncertainty, which step 1 changes.

**Problem.** Sensors rarely die at once. They drift, get noisy or freeze first.

**What we add**

- Every filter output says which sensor it came from and which way the reading leaned.
- `Health`: logic that watches those outputs and reports when a sensor starts leaning
  high or low, gets noisier than specified, or goes suspiciously quiet.

**Done when**

- A healthy sensor is flagged no more often than documented.
- Drift, extra noise and a frozen output are each detected and told apart.
- One glitch rarely counts as a failing sensor, and the docs say how rarely.

**Good to know.** A window of 50 readings with one glitch is still reported about 1 time in
110. Longer windows make that rarer.

**Limit.** Two sensors that disagree show that something is wrong, not which of them it
is. That takes a third sensor or a good motion model.

## Step 3: stress tester (done)

**Problem.** A pipeline that works on one recording can be a hair away from failing.

**What we add** (host only, behind the `std` feature)

- Wrappers that disturb a recording: timestamp jitter, delay, dropouts, clock drift,
  noise, glitches, stuck values and reordering. All are seeded, so a failure can be
  repeated.
- A scan that raises one disturbance until the decisions differ from the undisturbed
  run, and reports the margin: "safe up to 41 ms of jitter".
- A way to say when two runs count as the same, for example the same events within
  50 ms.

**Done when**

- Margins match hand-computed ones on simple pipelines.
- The same seed always gives the same report.
- It fits in a normal `cargo test`, so CI can fail when a margin shrinks.

**Good to know.** Margins are not always monotonic: 40 ms of jitter may fail where 50 ms
passes. So it tries every level instead of searching, and the report shows them all.

**Time limits.** Disturbances change the data and its order, but not the moment it arrives.
To test watchdogs and time limits, play the recording with `OnTime` on a mock clock.

## Step 4: safe shutdown (done)

**Problem.** When something goes wrong, everything that can do harm has to be turned off,
even if the rider in charge is stuck.

**Still to do.** Measure the reaction time on real chips, and add an example panic handler for
each chip family.

The design is in [docs/SAFE_SHUTDOWN.md](docs/SAFE_SHUTDOWN.md).

**Done when**

- However a fault is timed, no actuator receives a command after it has been made safe.
  Tested by tripping at every single step of a recording.
- Riders that are idle, stuck in a write or not started yet are all covered.
- The system knows whether everything really is off, and escalates if not.

## Step 5: black box (done)

**Problem.** When a device does something odd in the field, the data that explains it is
gone.

**What we add**

- A recorder that keeps the last few seconds of raw input in a fixed RAM buffer, and
  goes on for a moment after a trigger.
- Triggers are ordinary riders: a decision, a health report or a gap.
- A compact, versioned format that holds raw inputs and timestamps, including the clock
  fixes and losses, so that a replay sees exactly what the device saw.
- A host tool that feeds a recording through the same riders.

**Done when**

- A replayed recording gives the same outputs as the original run, bit for bit on a host.
- A power cut while saving never damages an earlier recording.
- Recording has a known, fixed cost in RAM and time per sample.

**What it is built on.** `sequential-storage` manages the flash and `postcard` defines how
values are written.

**Good to know.** Raw inputs alone are not enough for an exact replay, because filters remember
what came before. So the recorder also saves the logic's memory from time to time. This
has a second use: chips and computers can round differently, and comparing the memories
shows whether they did.

**Still to do.** Measure how long it takes to record one item on a real chip. Compression:
timestamps take almost half the space, so `gortsz` or `tsz-compress` may be worth a look.

## Step 6: streaming

The design is in [docs/STREAMING.md](docs/STREAMING.md).

1. A stream format, pluggable compression and a viewer. **Done.**
2. A codec for sensors, and batches of samples. **Done** for streams, not yet for the black
   box.
3. Lidar: point clouds, corrected for motion. **Done.** Not yet tried with a real scanner.
4. Cameras: images in strips. **Done.** Not yet tried with a real camera.
5. Messages to the device, with riders as the hooks. **Done.** Not yet tried on a chip.

## Step 7: checks on every rider

`Rider::watched` checks what a rider puts out and warns if it is out of bounds. **Done**, with
range, jump, gap, clock, NaN, spread, median shift and noise scale. All of them are off until
switched on, and the window can have any size from 8 up.

**Still to do.** Measure the time per reading on a real chip. More checks when someone needs
them, such as a trend or a single frequency that stands out.

## Step 8: less wiring

What the demo has to do by hand should be part of the library.

1. Shorter types, waves that know what to drop, `tx` and `rx` without `unwrap`, `map`. **Done.**
2. Channels that repeat their last value for those who connect late, and settings with a default
   that report what counts right now. **Done** with `State` and `Setting::new`.
3. A client for programs on a computer, and one call for both directions on the device. **Done** with
   `Client` and `Link::connect`.
4. Clearer names, such as `Timeout` for what was called `Watchdog`, and no more doubles such as two
   types called `Status`. **Done.**

## Step 9: motion sensors

**Problem.** A gyroscope drifts and an accelerometer feels every shake. Cheap ones also have
offsets and scales that are off by a few percent, and no filter can see all of that.

1. `AttitudeFilter`: which way is up, from both together, with the gyroscope's offset. **Done.** An
   independent review found that swinging the board around a joint ruined the first version. Its
   simulations had only pushed the board in ways that had nothing to do with how it turned.
2. An example on a real board, with a screen. **Written**, but it has not run on the board yet. See
   `boards/esp32-s3-lcd-1.28`.
3. A calibration mode: `Calibrator`. A button starts it, or anything else that sends a `Start`.
   Six positions, each side up once, give the offsets of both sensors and the accelerometer's
   scales. With 12 or more it also finds axes that are not at right angles. `to_bytes` turns the
   result into something that can be kept in flash. **Done.**
4. A rider that applies it: `Compensate`. It sits between the raw wave and a new, compensated one,
   which the filter then listens to. **Done.**

   ```text
   sensor -> RAW -> Compensate -> COMPENSATED -> AttitudeFilter -> ATTITUDE
               \-> Calibrator -> coefficients -^
   ```

   Both waves carry the same type, `Imu`, so the filter does not notice, and without a
   calibration it works as it does now.

All of this was in the library at first. It is about one kind of sensor, so its math is in Trimline and its riders are in `demo/motion` now, see step 11.
The names changed a little there.

**Shown so far.** Simulated sensors with known errors get the right coefficients within the
uncertainty that the calibration states. A device that turns is refused, and so is a push, but the
latter only if there are more than the six positions that are necessary.

**Still to do.** Try it on the board, and record real movements to test against. The gyroscope's scale: between two positions, the direction of
gravity tells how far it really turned. Changes with temperature.

## Step 10: control

**Problem.** Between a good estimate and a motor, there was nothing. And control and estimation
belong together, in a library that does not depend on Embassy.

1. The math of `Kalman`, `Health`, `AttitudeFilter` and `Calibrator` lives in
   [skeg](https://github.com/ChanceCuddeback/Skeg/tree/main/crates/skeg) now, next to PID, LQR, LQG and
   more. Nothing changes for riders, and the results are the same down to the last bit. **Done.**
2. `Timed` runs any of its controllers in a rider, and recordings of them can be replayed. **Done.**
3. A demo that balances a pendulum, on a computer and on the emulated chip. **Done**, see
   `demo/cartpole`.
4. A plan that swings the pendulum up, with skeg's `optimize`. `demo/cartpole` has the logic, and the
   emulated chip counts what it costs. **Done.** It only needs the encoders, because skeg's `Mhe` finds
   the speeds.
5. Solvers next to a loop with a hard deadline: `Background`, `Follow` and `Meter`. **Done**, see
   `surf::background`. On the emulated chip, a loop with 1 kHz gives every command on time, whatever the solver
   does. Still to do: the same on real hardware, and on a second core.

Clock sync stays here, because what it estimates is the timestamps themselves.

**Still to do.** Real hardware.

## Step 11: one job for each library

**Problem.** Surf had wrappers for filters, and both libraries had code for motion sensors. So it was unclear what belongs
where, and every new filter would have needed another wrapper.

1. **Surf moves data, and Skeg does the math.** `AGENTS.md` says what that means, and `tests/scope.rs` checks it. **Done.**
2. One adapter for everything: `Timed` runs filters and their monitors as well as controllers. `surf::kalman` and
   `surf::health` are gone. A recording of a Kalman filter still has the same bytes. **Done.**
3. Code for one kind of sensor is in the demos: `demo/motion` and `demo/robot`. **Done.**
4. A library of its own for bodies in space, on top of Skeg: [Trimline](https://github.com/ChanceCuddeback/Trimline). It has the
   math of `demo/motion` now, and only the riders are left in the demo. Recordings keep their bytes. **Done.**

## Step 12: computers and simulations

**Problem.** Riders also run on the computer inside of a robot, but there, every program had its own code for connections.
And a lineup that controls something could only be tried in real time, with another result each time.

1. Connections for a computer: `surf::port` with TCP, UDP and serial ports, behind `std` and `serial`. **Done.** The demos and the
   viewer use it.
2. A clock that belongs to the simulation: `surf::sim`. **Done.** A test launches all riders of `demo/cartpole` on an
   Embassy executor, twice, and compares every bit. `demo/simulated` balances the pendulum for a minute, in about 0.2 seconds.

**Still to do.** UDP in the viewer. A physics engine as the world, which belongs into another library. Try serial ports with real
cables: so far, only simulated ones were unplugged.

## More from the review

An independent review in December 2026 found the problems that led to steps in between. These points
of it came later:

- **Counting what is dropped.** `count_dropped` on `Kalman`, `AttitudeFilter`, `Synced`, `InOrder` and the
  tracks of `Align`. **Done.**
- **Warnings in a full queue.** Harmless ones could push out the one that should trip a `Halt`.
  `put_into` puts the decision in front of the queue. **Done.**
- **Smaller outputs.** `Attitude::brief` has 56 bytes with its timestamp instead of 216. **Done.**
- **Tests on a chip.** CI runs riders on an emulated Cortex-M4F: interrupts at any instruction, a real
  timer, shutdown, and filters that have to give the same numbers as on a computer. It also counts
  instructions and bytes. **Done**, see `boards/emulated`.
- **The motion sensor's data lock. Open.** A reading can fall into the moment in which the sensor updates it.
  The filter copes with a single odd one, but we should look on the board whether it happens.

## Later

- Measure time on real chips. So far, there are only counted instructions.
- A constant bias per sensor as part of the filter's uncertainty. Step 1 lays the
  groundwork.
- Fixed-point operators.

## Not planned

- A scheduler or a robotics framework. Embassy and other projects do these well.
- Our own matrix or flash library, or general-purpose compression. A small codec for sensor
  data is the exception, because existing libraries hardly shrink noisy readings.
