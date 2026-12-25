# Working on this repository

`crabsurf` (`use surf::…`) is a Rust library for real-time time series data on microcontrollers.
It is `no_std`, has no heap in the core and no `unsafe`, and builds on Embassy.

## What belongs in here

Surf moves data on real systems: from sensors to logic to actuators, in time, and with a record of it. Nothing else.

- **No control and no estimation.** That is [skeg](https://github.com/ChanceCuddeback/Skeg/tree/main/crates/skeg). If code
  needs a model of the thing that is measured, it is not for Surf. Synchronizing clocks, smoothing by timestamp,
  resampling and thresholds need none.
- **Surf uses only the interfaces of skeg,** such as `Controller` and `Policy`, and never an algorithm.
  `tests/scope.rs` checks that. Skeg knows nothing about Surf.
- **No code for one kind of sensor or machine:** no drivers, units, calibrations or models. Message formats that a
  viewer has to understand are fine, such as images and point clouds.
- **Such code starts in the demo or the board that needs it.** If a second project wants it, it moves into a library
  for that. For anything about bodies in space, that is [trimline](https://github.com/ChanceCuddeback/Trimline).

## Rules

Before writing or reviewing Rust, read `.claude/skills/rust-skills/SKILL.md`. It is an index of
rules, and tells which ones to open. `docs/RUST_RULES.md` lists where this project deviates
from them and why. Those decisions win.

On top of that:

- Never use `unsafe`. Never allocate outside of `std` code.
- Logic does not read the clock or do I/O. It gets samples with timestamps, so that every test
  can replay it exactly.
- If something can be lost, count it, and let the user choose between losing and waiting.
- What is sent or stored has a fixed format. A change of it needs a new version number, and the
  tests that spell out its bytes guard that.
- Comments and docs are in plain English for people who are new to the topic. State units, limits
  and what does not work.
- Test against something that is known to be true, such as a formula or a simulated world, and
  not against what the code happens to return. Break the code on purpose to see the test fail.

## Where things are

| Path | What |
| --- | --- |
| `src/` | the library |
| `tests/` | its tests, one file per topic |
| `view/` | the viewer for streams, a package of its own |
| `demo/` | programs that run without hardware, a workspace of its own. Models and code for sensors are in here too. `simulated` has a simulated clock, so it is built on its own. |
| `boards/` | firmware for real boards, and for an emulated one. Each is a package of its own and may need its own compiler. |
| [skeg](https://github.com/ChanceCuddeback/Skeg/tree/main/crates/skeg) | the math of filters and controllers, in another repository. It has no clock and knows nothing about riders. |
| `docs/RIDERS.md` | everything that plugs into a rider. A test fails if something is missing there. |
| `docs/` | designs and decisions, `ROADMAP.md` is in the root |

## Checks

CI runs these. Run them before every push.

```sh
cargo fmt --check
cargo clippy --all-targets --features std,flash,heatshrink,serial,sim,defmt
cargo test --features std,flash,heatshrink,serial,sim
cargo test --features std,flash,heatshrink,serial,sim --no-default-features
cargo doc --no-deps --features std,flash,heatshrink,serial,sim
(cd view && cargo fmt --check && cargo clippy --all-targets && cargo test)
(cd demo && cargo fmt --all --check && cargo clippy --all-targets && cargo test)
(cd demo && cargo clippy --all-targets -p simulated && cargo test -p simulated)
```

CI treats warnings as errors and also builds for four kinds of chips, and the firmware in `boards/`.

## Branches

Work on a branch of its own and open a pull request into `dev`. `main` only gets what has proven
itself on `dev`. Nobody pushes to either of them directly.
